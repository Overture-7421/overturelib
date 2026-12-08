// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Traction-, COM-, and battery-budget-constrained swerve setpoint generator.
 *
 * <p>Given the previous feasible setpoint and a desired robot-relative velocity, this generator
 * computes the largest physically feasible acceleration step over {@code dt} such that:
 *
 * <ol>
 *   <li>Every wheel stays inside its per-wheel tire friction circle {@code mu * N_i(COM, accel)}.
 *   <li>Every drive motor stays inside its stator current and back-EMF voltage envelope at live
 *       battery voltage.
 *   <li>Every wheel maintains a minimum normal-load margin (automatic anti-tip protection).
 *   <li>Total accelerating drivetrain supply current stays within the live battery current budget
 *       (braking draws no supply power and is never throttled by battery budget).
 * </ol>
 *
 * <p>Because all constraints are physical, the generator is completely teleop/auto agnostic: both
 * driver inputs and path followers pass through the exact same loop.
 */
public final class SwerveSetpointGenerator {
  // Physical safety margins (change with care: tightening reduces tip/slip headroom).
  private static final double kMinTipLoadFraction = 0.12;
  static final double kTractionMargin = 0.96;
  private static final double kPivotCentripetalReserveFraction = 0.84;

  // Iterative solver & wheel velocity direction thresholds.
  private static final double kWheelDirectionMinSpeedMps = 0.10;
  private static final int kSolverMaxPasses = 3;
  private static final double kSolverConvergenceEps = 0.01;
  private static final double kMinSupplyBudgetScale = 0.15;
  private static final double kMinTipAccelMps2 = 0.5;
  private static final double kFreeMotionMinTipScale = 0.25;
  private static final double kBrakingPowerDotThreshold = -0.05;

  // Pareto friction-circle split between translation and yaw (higher yaw bias = snappier turning
  // under simultaneous full-throttle strafing).
  private static final double kMinLinearDemandRatio = 0.025;
  private static final double kSpinBrakingProductThreshold = -0.5;
  private static final double kYawBrakeBias = 1.35;
  private static final double kYawAccelBias = 0.80;
  private static final double kYawReserveMinFraction = 0.35;
  private static final double kYawReserveMaxFraction = 0.98;
  private static final double kEps = 1e-6;

  private final ChassisProfile profile;
  private final SwerveDriveKinematics kinematics;

  /**
   * Constructs a physics-constrained setpoint generator for {@code profile} and {@code kinematics}.
   * Owned internally by {@link DrivetrainDynamics} and usable directly in trajectory or dynamics
   * simulations.
   *
   * @param profile physical drivetrain specification
   * @param kinematics matching 4-module swerve kinematics
   */
  public SwerveSetpointGenerator(ChassisProfile profile, SwerveDriveKinematics kinematics) {
    this.profile = profile;
    this.kinematics = kinematics;
  }

  /**
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds} rotating around the
   * chassis center. Use this overload when no off-center pivot point is active.
   *
   * @param prev previous feasible setpoint
   * @param desiredSpeeds requested robot-relative velocities
   * @param dtSeconds loop period in seconds
   * @param batteryVoltageV live battery voltage in volts
   * @param currentCoF active tire-carpet friction coefficient (static or online-adapted)
   * @param supplyCurrentBudgetA maximum allowed total drivetrain supply current (A), or {@link
   *     Double#POSITIVE_INFINITY} for unlimited
   * @param perWheelGripScale optional per-wheel traction trim in {@code (0, 1]} (null = all 1.0)
   * @return next physically feasible setpoint with exact per-wheel feedforward force and accel
   */
  public SwerveSetpoint generate(
      SwerveSetpoint prev,
      ChassisVelocities desiredSpeeds,
      double dtSeconds,
      double batteryVoltageV,
      double currentCoF,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale) {
    return generate(
        prev,
        desiredSpeeds,
        dtSeconds,
        batteryVoltageV,
        currentCoF,
        supplyCurrentBudgetA,
        perWheelGripScale,
        Translation2d.ZERO);
  }

  /**
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds} while optionally
   * keeping an off-center {@code centerOfRotation} strictly planted under traction, anti-tip, and
   * battery limits. Called every tick by {@link DrivetrainDynamics#step}.
   *
   * @param prev previous feasible setpoint
   * @param desiredSpeeds requested robot-relative velocities at chassis center
   * @param dtSeconds loop period in seconds
   * @param batteryVoltageV live battery voltage in volts
   * @param currentCoF active tire-carpet friction coefficient (static or online-adapted)
   * @param supplyCurrentBudgetA maximum allowed total drivetrain supply current (A), or {@link
   *     Double#POSITIVE_INFINITY} for unlimited
   * @param perWheelGripScale optional per-wheel traction trim in {@code (0, 1]} (null = all 1.0)
   * @param centerOfRotation active robot-frame center of rotation (meters); pass {@link
   *     Translation2d#ZERO} for normal driving
   * @return next physically feasible setpoint with exact per-wheel feedforward force and accel
   */
  public SwerveSetpoint generate(
      SwerveSetpoint prev,
      ChassisVelocities desiredSpeeds,
      double dtSeconds,
      double batteryVoltageV,
      double currentCoF,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale,
      Translation2d centerOfRotation) {
    double dt = Math.clamp(dtSeconds, 1e-3, 0.1);
    double battV = Math.clamp(batteryVoltageV, 6.0, 14.0);
    double mu = Math.clamp(currentCoF, 0.3, 1.8);
    Translation3d com = profile.currentCenterOfMass();
    boolean lockPivot = centerOfRotation != null && centerOfRotation.getNorm() > 1e-4;

    double maxPhysicalLinearAccel = computeMaxPhysicalLinearAccel(mu, com);
    ChassisVelocities feasibleDesired =
        clampPivotOrbitSpeed(desiredSpeeds, centerOfRotation, com, maxPhysicalLinearAccel);

    // First saturate desired speeds to mechanical wheel free speed (back-EMF at live battery
    // voltage is enforced physically by maxMotorForceNewtons below).
    double maxSpeed = profile.maxModuleSpeedMetersPerSec();
    ChassisVelocities target = desaturateChassisSpeeds(feasibleDesired, maxSpeed, lockPivot);

    // Express the previous setpoint's velocity in the CURRENT robot frame (which rotated by
    // dTheta = prevOmega * dt since last loop) so (target - prevInCurrentFrame) / dt includes the
    // centripetal acceleration (omega x v) automatically.
    double prevOmega = prev.chassisSpeeds.omega;
    double dTheta = prevOmega * dt;
    double cosD = Math.cos(dTheta);
    double sinD = Math.sin(dTheta);
    double prevVx = prev.chassisSpeeds.vx * cosD + prev.chassisSpeeds.vy * sinD;
    double prevVy = -prev.chassisSpeeds.vx * sinD + prev.chassisSpeeds.vy * cosD;

    double statorForceLimit = profile.maxMotorForceNewtons(0.0, battV, false);
    double[] wheelSpeed = new double[4];
    double[] velDirX = new double[4];
    double[] velDirY = new double[4];
    double[] wheelVoltForceCap = new double[4];
    computeWheelVelocityEnvelope(
        prev,
        prevVx,
        prevVy,
        prevOmega,
        battV,
        statorForceLimit,
        wheelSpeed,
        velDirX,
        velDirY,
        wheelVoltForceCap);

    double[] solvedAccel =
        lockPivot
            ? solveLockedPivotAccel(
                prev,
                target,
                prevVx,
                prevVy,
                prevOmega,
                dt,
                com,
                mu,
                battV,
                statorForceLimit,
                maxPhysicalLinearAccel,
                supplyCurrentBudgetA,
                perWheelGripScale,
                wheelSpeed,
                velDirX,
                velDirY,
                wheelVoltForceCap)
            : solveFreeMotionAccel(
                target,
                prevVx,
                prevVy,
                prevOmega,
                dt,
                com,
                mu,
                battV,
                statorForceLimit,
                maxPhysicalLinearAccel,
                supplyCurrentBudgetA,
                perWheelGripScale,
                wheelSpeed,
                velDirX,
                velDirY,
                wheelVoltForceCap);

    return buildNextSetpoint(
        prev,
        prevVx,
        prevVy,
        prevOmega,
        solvedAccel[0],
        solvedAccel[1],
        solvedAccel[2],
        dt,
        com,
        mu,
        battV,
        statorForceLimit,
        maxSpeed,
        perWheelGripScale,
        lockPivot,
        centerOfRotation);
  }

  /** Computes the maximum horizontal acceleration allowed by tire grip and COM anti-tip margin. */
  private double computeMaxPhysicalLinearAccel(double mu, Translation3d com) {
    double maxAccel = mu * ChassisProfile.kGravityMps2;
    double halfSpan = profile.minSupportMarginMeters(com);
    if (com.getZ() > 1e-3 && halfSpan > 1e-3) {
      double antiTipAccel =
          ChassisProfile.kGravityMps2 * (halfSpan / com.getZ()) * (1.0 - kMinTipLoadFraction);
      maxAccel = Math.min(maxAccel, antiTipAccel);
    }
    return maxAccel;
  }

  /**
   * When pivoting around an off-center point, bounds spin rate so centrifugal orbit load stays
   * inside tire friction and anti-tip limits, keeping the pivot planted.
   */
  private ChassisVelocities clampPivotOrbitSpeed(
      ChassisVelocities desiredSpeeds,
      Translation2d centerOfRotation,
      Translation3d com,
      double maxPhysicalLinearAccel) {
    if (centerOfRotation == null
        || centerOfRotation.getNorm() <= 1e-4
        || Math.abs(desiredSpeeds.omega) <= kEps) {
      return desiredSpeeds;
    }
    double px = centerOfRotation.getX();
    double py = centerOfRotation.getY();
    double rCom = Math.hypot(px - com.getX(), py - com.getY());
    if (rCom <= 1e-3) {
      return desiredSpeeds;
    }
    double maxPivotOmega =
        Math.sqrt((kPivotCentripetalReserveFraction * maxPhysicalLinearAccel) / rCom);
    if (Math.abs(desiredSpeeds.omega) <= maxPivotOmega) {
      return desiredSpeeds;
    }
    double vxAtPivot = desiredSpeeds.vx - desiredSpeeds.omega * py;
    double vyAtPivot = desiredSpeeds.vy + desiredSpeeds.omega * px;
    double clampedOmega = Math.copySign(maxPivotOmega, desiredSpeeds.omega);
    return new ChassisVelocities(
        vxAtPivot + clampedOmega * py, vyAtPivot - clampedOmega * px, clampedOmega);
  }

  /**
   * Precomputes each wheel's planar velocity direction and forward back-EMF force limit. Motor
   * back-EMF bounds only forward accelerating force along wheel velocity; cornering and braking
   * keep full stator force capacity.
   */
  private void computeWheelVelocityEnvelope(
      SwerveSetpoint prev,
      double prevVx,
      double prevVy,
      double prevOmega,
      double battV,
      double statorForceLimit,
      double[] wheelSpeed,
      double[] velDirX,
      double[] velDirY,
      double[] wheelVoltForceCap) {
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      double vix = prevVx - prevOmega * loc.getY();
      double viy = prevVy + prevOmega * loc.getX();
      double spd = Math.hypot(vix, viy);
      wheelSpeed[i] = spd;
      if (spd > kWheelDirectionMinSpeedMps) {
        velDirX[i] = vix / spd;
        velDirY[i] = viy / spd;
        wheelVoltForceCap[i] = profile.maxMotorForceNewtons(spd, battV, true);
      } else {
        velDirX[i] = prev.moduleStates[i].angle.getCos();
        velDirY[i] = prev.moduleStates[i].angle.getSin();
        wheelVoltForceCap[i] = statorForceLimit;
      }
    }
  }

  private void computeWheelForceCaps(
      double[] loads,
      double mu,
      double[] perWheelGripScale,
      double statorForceLimit,
      double[] out) {
    for (int i = 0; i < 4; i++) {
      double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
      double grip = kTractionMargin * mu * loads[i] * gripTrim;
      out[i] = Math.min(grip, statorForceLimit);
    }
  }

  /**
   * Solves coupled linear + angular acceleration around an off-center pivot. Scales only the step
   * delta on top of steady centripetal orbit acceleration so a planted pivot stays strictly zero.
   */
  private double[] solveLockedPivotAccel(
      SwerveSetpoint prev,
      ChassisVelocities target,
      double prevVx,
      double prevVy,
      double prevOmega,
      double dt,
      Translation3d com,
      double mu,
      double battV,
      double statorForceLimit,
      double maxPhysicalLinearAccel,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale,
      double[] wheelSpeed,
      double[] velDirX,
      double[] velDirY,
      double[] wheelVoltForceCap) {
    double baseAx = (prev.chassisSpeeds.vx - prevVx) / dt;
    double baseAy = (prev.chassisSpeeds.vy - prevVy) / dt;
    double deltaAx = (target.vx - prev.chassisSpeeds.vx) / dt;
    double deltaAy = (target.vy - prev.chassisSpeeds.vy) / dt;
    double deltaAlpha = (target.omega - prevOmega) / dt;

    double baseReqFx = profile.massKg() * baseAx;
    double baseReqFy = profile.massKg() * baseAy;
    double deltaReqFx = profile.massKg() * deltaAx;
    double deltaReqFy = profile.massKg() * deltaAy;
    double deltaReqTau = profile.moiKgM2() * deltaAlpha;

    double avgRadius = profile.averageWheelRadiusMeters();
    double maxPhysicalAlpha =
        (profile.massKg() * maxPhysicalLinearAccel * avgRadius) / Math.max(0.5, profile.moiKgM2());
    double trialScale = maxCircleScale(baseAx, baseAy, deltaAx, deltaAy, maxPhysicalLinearAccel);
    if (Math.abs(deltaAlpha) > maxPhysicalAlpha && Math.abs(deltaAlpha) > kEps) {
      trialScale = Math.min(trialScale, maxPhysicalAlpha / Math.abs(deltaAlpha));
    }

    double powerDot = prevVx * deltaAx + prevVy * deltaAy + 0.25 * prevOmega * deltaAlpha;
    double[] baseFx = new double[4];
    double[] baseFy = new double[4];
    double[] deltaFx = new double[4];
    double[] deltaFy = new double[4];
    double[] wheelCap = new double[4];
    double pivotScale = trialScale;

    for (int pass = 0; pass < kSolverMaxPasses; pass++) {
      double ax = baseAx + pivotScale * deltaAx;
      double ay = baseAy + pivotScale * deltaAy;
      double[] loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);

      double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
      double tipCap = 1.0;
      if (minFrac < kMinTipLoadFraction && Math.hypot(ax, ay) > kMinTipAccelMps2) {
        tipCap = Math.max(0.0, pivotScale * (1.0 - (kMinTipLoadFraction - minFrac)));
        loads =
            WeightTransferModel.computeNormalLoads(
                profile, com, baseAx + tipCap * deltaAx, baseAy + tipCap * deltaAy);
      }

      computeWheelForceCaps(loads, mu, perWheelGripScale, statorForceLimit, wheelCap);
      allocateWrenchByWeights(wheelCap, baseReqFx, baseReqFy, 0.0, baseFx, baseFy);
      allocateWrenchByWeights(wheelCap, deltaReqFx, deltaReqFy, deltaReqTau, deltaFx, deltaFy);

      double nextScale = Math.min(trialScale, tipCap);
      for (int i = 0; i < 4; i++) {
        nextScale =
            Math.min(
                nextScale,
                maxCircleScale(baseFx[i], baseFy[i], deltaFx[i], deltaFy[i], wheelCap[i]));
        if (wheelSpeed[i] > kWheelDirectionMinSpeedMps) {
          double bPar = baseFx[i] * velDirX[i] + baseFy[i] * velDirY[i];
          double dPar = deltaFx[i] * velDirX[i] + deltaFy[i] * velDirY[i];
          nextScale = Math.min(nextScale, maxHalfPlaneScale(bPar, dPar, wheelVoltForceCap[i]));
        }
      }
      nextScale = Math.clamp(nextScale, 0.0, 1.0);

      double totalSupplyA = 0.0;
      for (int i = 0; i < 4; i++) {
        double fx = baseFx[i] + nextScale * deltaFx[i];
        double fy = baseFy[i] + nextScale * deltaFy[i];
        double fPar = fx * velDirX[i] + fy * velDirY[i];
        totalSupplyA += profile.estimateSupplyCurrentAmps(fPar, wheelSpeed[i], battV);
      }
      if (Double.isFinite(supplyCurrentBudgetA)
          && totalSupplyA > supplyCurrentBudgetA + kEps
          && powerDot >= kBrakingPowerDotThreshold) {
        nextScale *= Math.clamp(supplyCurrentBudgetA / totalSupplyA, 0.0, 1.0);
      }

      boolean converged = Math.abs(nextScale - pivotScale) < kSolverConvergenceEps;
      pivotScale = nextScale;
      if (converged) {
        break;
      }
    }

    return new double[] {
      baseAx + pivotScale * deltaAx, baseAy + pivotScale * deltaAy, pivotScale * deltaAlpha
    };
  }

  /**
   * Solves unconstrained chassis motion via demand-weighted Pareto friction-circle allocation:
   * reserve a slice for yaw, fill remaining capacity with linear accel, then expand yaw into any
   * unused headroom.
   */
  private double[] solveFreeMotionAccel(
      ChassisVelocities target,
      double prevVx,
      double prevVy,
      double prevOmega,
      double dt,
      Translation3d com,
      double mu,
      double battV,
      double statorForceLimit,
      double maxPhysicalLinearAccel,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale,
      double[] wheelSpeed,
      double[] velDirX,
      double[] velDirY,
      double[] wheelVoltForceCap) {
    double reqAx = (target.vx - prevVx) / dt;
    double reqAy = (target.vy - prevVy) / dt;
    double reqAlpha = (target.omega - prevOmega) / dt;

    double reqLinAccel = Math.hypot(reqAx, reqAy);
    double linClamp =
        (reqLinAccel > maxPhysicalLinearAccel && reqLinAccel > kEps)
            ? maxPhysicalLinearAccel / reqLinAccel
            : 1.0;
    double avgRadius = profile.averageWheelRadiusMeters();
    double maxPhysicalAlpha =
        (profile.massKg() * maxPhysicalLinearAccel * avgRadius) / Math.max(0.5, profile.moiKgM2());
    double angClamp =
        (Math.abs(reqAlpha) > maxPhysicalAlpha && Math.abs(reqAlpha) > kEps)
            ? maxPhysicalAlpha / Math.abs(reqAlpha)
            : 1.0;
    reqAx *= linClamp;
    reqAy *= linClamp;
    reqAlpha *= angClamp;

    double linScale = 1.0;
    double angScale = 1.0;
    double fullReqFx = profile.massKg() * reqAx;
    double fullReqFy = profile.massKg() * reqAy;
    double fullReqTau = profile.moiKgM2() * reqAlpha;
    double powerDot = prevVx * reqAx + prevVy * reqAy + 0.25 * prevOmega * reqAlpha;
    double uLin =
        Math.clamp(Math.hypot(reqAx, reqAy) / Math.max(kEps, maxPhysicalLinearAccel), 0.0, 1.0);
    double uYaw = Math.clamp(Math.abs(reqAlpha) / Math.max(kEps, maxPhysicalAlpha), 0.0, 1.0);
    boolean hasLinearReq = uLin > kMinLinearDemandRatio;
    boolean brakingSpin = (prevOmega * reqAlpha) < kSpinBrakingProductThreshold;
    double yawReserveFrac = computeYawReserveFraction(uLin, uYaw, hasLinearReq, brakingSpin);

    double[] tauFx = new double[4];
    double[] tauFy = new double[4];
    double[] linFx = new double[4];
    double[] linFy = new double[4];
    double[] wheelCap = new double[4];

    for (int pass = 0; pass < kSolverMaxPasses; pass++) {
      double ax = reqAx * linScale;
      double ay = reqAy * linScale;
      double[] loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);

      double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
      double tipCap = 1.0;
      if (minFrac < kMinTipLoadFraction && Math.hypot(ax, ay) > kMinTipAccelMps2) {
        tipCap =
            Math.max(kFreeMotionMinTipScale, linScale * (1.0 - (kMinTipLoadFraction - minFrac)));
        loads =
            WeightTransferModel.computeNormalLoads(profile, com, reqAx * tipCap, reqAy * tipCap);
      }

      computeWheelForceCaps(loads, mu, perWheelGripScale, statorForceLimit, wheelCap);

      // Step 1: demand-weighted yaw slice.
      allocateWrenchByWeights(wheelCap, 0.0, 0.0, fullReqTau, tauFx, tauFy);
      double baseAngScale = 1.0;
      for (int i = 0; i < 4; i++) {
        double fYawCap = wheelCap[i] * yawReserveFrac;
        double fYawMag = Math.hypot(tauFx[i], tauFy[i]);
        if (fYawMag > fYawCap + kEps && fYawMag > kEps) {
          baseAngScale = Math.min(baseAngScale, fYawCap / fYawMag);
        }
        if (!hasLinearReq && wheelSpeed[i] > kWheelDirectionMinSpeedMps) {
          double tPar = tauFx[i] * velDirX[i] + tauFy[i] * velDirY[i];
          baseAngScale = Math.min(baseAngScale, maxHalfPlaneScale(0.0, tPar, wheelVoltForceCap[i]));
        }
      }
      baseAngScale = Math.clamp(baseAngScale, 0.0, 1.0);

      // Step 2: linear fills the remaining friction circle and longitudinal back-EMF cap.
      allocateWrenchByWeights(wheelCap, fullReqFx, fullReqFy, 0.0, linFx, linFy);
      double nextLinScale = tipCap;
      for (int i = 0; i < 4; i++) {
        double bx = tauFx[i] * baseAngScale;
        double by = tauFy[i] * baseAngScale;
        nextLinScale =
            Math.min(nextLinScale, maxCircleScale(bx, by, linFx[i], linFy[i], wheelCap[i]));
        if (wheelSpeed[i] > kWheelDirectionMinSpeedMps) {
          double bPar = bx * velDirX[i] + by * velDirY[i];
          double dPar = linFx[i] * velDirX[i] + linFy[i] * velDirY[i];
          nextLinScale =
              Math.min(nextLinScale, maxHalfPlaneScale(bPar, dPar, wheelVoltForceCap[i]));
        }
      }
      nextLinScale = Math.clamp(nextLinScale, 0.0, 1.0);

      // Battery supply current budget: throttle accelerating linear draw first.
      double linSupplyA = 0.0;
      for (int i = 0; i < 4; i++) {
        double fx = tauFx[i] * baseAngScale + linFx[i] * nextLinScale;
        double fy = tauFy[i] * baseAngScale + linFy[i] * nextLinScale;
        double fPar = fx * velDirX[i] + fy * velDirY[i];
        linSupplyA += profile.estimateSupplyCurrentAmps(fPar, wheelSpeed[i], battV);
      }
      if (Double.isFinite(supplyCurrentBudgetA)
          && linSupplyA > supplyCurrentBudgetA + kEps
          && powerDot >= kBrakingPowerDotThreshold
          && hasLinearReq) {
        nextLinScale *= Math.clamp(supplyCurrentBudgetA / linSupplyA, kMinSupplyBudgetScale, 1.0);
      }

      // Step 3: expand yaw into any remaining tire grip and motor headroom unused by linear.
      double nextAngScale = 1.0;
      for (int i = 0; i < 4; i++) {
        double lx = linFx[i] * nextLinScale;
        double ly = linFy[i] * nextLinScale;
        nextAngScale =
            Math.min(nextAngScale, maxCircleScale(lx, ly, tauFx[i], tauFy[i], wheelCap[i]));
        if (wheelSpeed[i] > kWheelDirectionMinSpeedMps) {
          double lPar = lx * velDirX[i] + ly * velDirY[i];
          double tPar = tauFx[i] * velDirX[i] + tauFy[i] * velDirY[i];
          nextAngScale =
              Math.min(nextAngScale, maxHalfPlaneScale(lPar, tPar, wheelVoltForceCap[i]));
        }
      }
      nextAngScale = Math.clamp(Math.max(nextAngScale, baseAngScale), 0.0, 1.0);

      if (!hasLinearReq && !brakingSpin && Double.isFinite(supplyCurrentBudgetA)) {
        double spinSupplyA = 0.0;
        for (int i = 0; i < 4; i++) {
          double fPar = (tauFx[i] * velDirX[i] + tauFy[i] * velDirY[i]) * nextAngScale;
          spinSupplyA += profile.estimateSupplyCurrentAmps(fPar, wheelSpeed[i], battV);
        }
        if (spinSupplyA > supplyCurrentBudgetA + kEps && powerDot >= kBrakingPowerDotThreshold) {
          nextAngScale *=
              Math.clamp(supplyCurrentBudgetA / spinSupplyA, kMinSupplyBudgetScale, 1.0);
        }
      }

      boolean converged =
          Math.abs(nextLinScale - linScale) < kSolverConvergenceEps
              && Math.abs(nextAngScale - angScale) < kSolverConvergenceEps;
      linScale = nextLinScale;
      angScale = nextAngScale;
      if (converged) {
        break;
      }
    }

    return new double[] {reqAx * linScale, reqAy * linScale, reqAlpha * angScale};
  }

  private static double computeYawReserveFraction(
      double uLin, double uYaw, boolean hasLinearReq, boolean brakingSpin) {
    if (!hasLinearReq) {
      return 1.0;
    }
    if (uYaw <= 1e-4) {
      return 0.0;
    }
    double yawBias = (brakingSpin ? kYawBrakeBias : kYawAccelBias) * uYaw;
    return Math.clamp(
        yawBias / Math.hypot(uLin, yawBias), kYawReserveMinFraction, kYawReserveMaxFraction);
  }

  /**
   * Integrates the converged acceleration into the next feasible setpoint, computes consistent
   * per-wheel forces and analytical azimuth velocity feedforward, and avoids snapping idle wheels.
   */
  private SwerveSetpoint buildNextSetpoint(
      SwerveSetpoint prev,
      double prevVx,
      double prevVy,
      double prevOmega,
      double finalAx,
      double finalAy,
      double finalAlpha,
      double dt,
      Translation3d com,
      double mu,
      double battV,
      double statorForceLimit,
      double maxSpeed,
      double[] perWheelGripScale,
      boolean lockPivot,
      Translation2d centerOfRotation) {
    double[] loads = WeightTransferModel.computeNormalLoads(profile, com, finalAx, finalAy);
    double[] finalCap = new double[4];
    computeWheelForceCaps(loads, mu, perWheelGripScale, statorForceLimit, finalCap);
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];
    allocateWrenchByWeights(
        finalCap,
        profile.massKg() * finalAx,
        profile.massKg() * finalAy,
        profile.moiKgM2() * finalAlpha,
        wheelFx,
        wheelFy);

    // Build the feasible chassis velocity and corresponding module states. When pivoting around
    // an off-center point, discretize at that point rather than at (0, 0) so the pivot stays
    // planted and linear motion of an off-center turret/end-effector has zero second-order skew.
    ChassisVelocities nextChassis =
        new ChassisVelocities(
            prevVx + finalAx * dt, prevVy + finalAy * dt, prevOmega + finalAlpha * dt);
    ChassisVelocities discretizedForWheels;
    if (lockPivot) {
      double px = centerOfRotation.getX();
      double py = centerOfRotation.getY();
      ChassisVelocities atPivot =
          new ChassisVelocities(
              nextChassis.vx - nextChassis.omega * py,
              nextChassis.vy + nextChassis.omega * px,
              nextChassis.omega);
      ChassisVelocities discPivot = atPivot.discretize(dt);
      discretizedForWheels =
          new ChassisVelocities(
              discPivot.vx + discPivot.omega * py,
              discPivot.vy - discPivot.omega * px,
              discPivot.omega);
    } else {
      discretizedForWheels = nextChassis.discretize(dt);
    }
    SwerveModuleVelocity[] nextModules = kinematics.toSwerveModuleVelocities(discretizedForWheels);
    SwerveDriveKinematics.desaturateWheelVelocities(nextModules, maxSpeed);

    // Body-frame coordinate time derivatives of (vx, vy) for exact analytical azimuth velocity FF:
    //   dv_body/dt = a_inertial - omega x v_body = (finalAx + omega * vy, finalAy - omega * vx).
    double bodyDvX = finalAx + nextChassis.omega * nextChassis.vy;
    double bodyDvY = finalAy - nextChassis.omega * nextChassis.vx;
    double maxAzRadS = profile.maxAzimuthRadPerSec();

    // Preserve previous wheel angles when commanding near-zero velocity (prevents idle wheel snap).
    double[] ffNewtons = new double[4];
    double[] ffAccelMps2 = new double[4];
    double[] azimuthVelRadPerSec = new double[4];
    double finalSupplyA = 0.0;

    for (int i = 0; i < 4; i++) {
      if (Math.abs(nextModules[i].velocity) < 1e-3) {
        nextModules[i] = new SwerveModuleVelocity(0.0, prev.moduleStates[i].angle);
      } else {
        nextModules[i] = nextModules[i].optimize(prev.moduleStates[i].angle);
      }

      Translation2d loc = profile.moduleLocation(i);
      double ux = discretizedForWheels.vx - discretizedForWheels.omega * loc.getY();
      double uy = discretizedForWheels.vy + discretizedForWheels.omega * loc.getX();
      double uSq = ux * ux + uy * uy;
      if (uSq > 0.0025) {
        double dux = bodyDvX - finalAlpha * loc.getY();
        double duy = bodyDvY + finalAlpha * loc.getX();
        double rawAzOmega = (ux * duy - uy * dux) / (uSq + 0.01);
        azimuthVelRadPerSec[i] = Math.clamp(rawAzOmega, -maxAzRadS, maxAzRadS);
      }

      // Compute exact longitudinal feedforward force & acceleration along the wheel's rolling axis.
      Rotation2d ang = nextModules[i].angle;
      double fLong = wheelFx[i] * ang.getCos() + wheelFy[i] * ang.getSin();
      ffNewtons[i] = fLong;
      ffAccelMps2[i] = (nextModules[i].velocity - prev.moduleStates[i].velocity) / dt;
      finalSupplyA += profile.estimateSupplyCurrentAmps(fLong, nextModules[i].velocity, battV);
    }

    return new SwerveSetpoint(
        nextChassis, nextModules, ffNewtons, ffAccelMps2, loads, finalSupplyA, azimuthVelRadPerSec);
  }

  private static double maxCircleScale(double bx, double by, double dx, double dy, double cap) {
    double a = dx * dx + dy * dy;
    if (a <= kEps * kEps) {
      return 1.0;
    }
    double b = bx * dx + by * dy;
    double c = (bx * bx + by * by) - cap * cap;
    if (a + 2.0 * b + c <= 0.0) {
      return 1.0;
    }
    if (c < 0.0) {
      double disc = Math.max(0.0, b * b - a * c);
      return Math.clamp((-b + Math.sqrt(disc)) / a, 0.0, 1.0);
    }
    return b < 0.0 ? Math.clamp(-b / a, 0.0, 1.0) : 0.0;
  }

  private static double maxHalfPlaneScale(double bPar, double dPar, double posCap) {
    if (bPar + dPar <= posCap + kEps || dPar <= kEps) {
      return 1.0;
    }
    if (bPar <= posCap) {
      return Math.clamp((posCap - bPar) / dPar, 0.0, 1.0);
    }
    return 0.0;
  }

  private ChassisVelocities desaturateChassisSpeeds(
      ChassisVelocities desired, double maxSpeed, boolean lockPivot) {
    SwerveModuleVelocity[] raw = kinematics.toSwerveModuleVelocities(desired);
    double highest = 0.0;
    for (SwerveModuleVelocity m : raw) {
      highest = Math.max(highest, Math.abs(m.velocity));
    }
    if (highest <= maxSpeed || highest < kEps) {
      return desired;
    }
    // Scale translation and rotation proportionally so high-speed turns stay responsive and
    // off-center pivots remain strictly planted. Callers that want translation priority can bound
    // desired omega before calling the chassis.
    double s = maxSpeed / highest;
    return new ChassisVelocities(desired.vx * s, desired.vy * s, desired.omega * s);
  }

  /**
   * Distributes required planar force (Fx, Fy) and yaw torque (Tau) across the 4 wheels
   * proportionally to each wheel's normal load N_i.
   *
   * <p>Heavily loaded wheels carry a larger share of both translation and rotation forces, matching
   * their larger friction circle mu * N_i and preventing light wheels from breaking loose.
   */
  private void allocateWrenchByWeights(
      double[] weights, double reqFx, double reqFy, double reqTau, double[] outFx, double[] outFy) {
    double sumW = 0.0;
    double sumWR2 = 0.0;
    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, weights[i]);
      Translation2d loc = profile.moduleLocation(i);
      double r2 = loc.getX() * loc.getX() + loc.getY() * loc.getY();
      sumW += w;
      sumWR2 += w * r2;
    }

    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, weights[i]);
      double frac = sumW > kEps ? w / sumW : 0.25;
      Translation2d loc = profile.moduleLocation(i);
      double rotCoeff = sumWR2 > kEps ? (w / sumWR2) * reqTau : 0.0;
      outFx[i] = frac * reqFx - rotCoeff * loc.getY();
      outFy[i] = frac * reqFy + rotCoeff * loc.getX();
    }
  }
}
