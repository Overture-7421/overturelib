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
  private static final double kMinTipLoadFraction = 0.12;
  private static final double kTractionMargin = 0.96;
  private static final double kEps = 1e-6;

  private final ChassisProfile profile;
  private final SwerveDriveKinematics kinematics;

  public SwerveSetpointGenerator(ChassisProfile profile, SwerveDriveKinematics kinematics) {
    this.profile = profile;
    this.kinematics = kinematics;
  }

  /**
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds}.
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
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds}.
   *
   * @param prev previous feasible setpoint
   * @param desiredSpeeds requested robot-relative velocities at chassis center
   * @param dtSeconds loop period in seconds
   * @param batteryVoltageV live battery voltage in volts
   * @param currentCoF active tire-carpet friction coefficient (static or online-adapted)
   * @param supplyCurrentBudgetA maximum allowed total drivetrain supply current (A), or {@link
   *     Double#POSITIVE_INFINITY} for unlimited
   * @param perWheelGripScale optional per-wheel traction trim in {@code (0, 1]} (null = all 1.0)
   * @param centerOfRotation active robot-frame center of rotation (meters); when non-zero, couples
   *     linear/angular limiting, caps centrifugal orbit rate, and discretizes around this point so
   *     the pivot stays strictly planted under speed, traction, and battery limits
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

    double maxPhysicalLinearAccel = mu * ChassisProfile.kGravityMps2;
    double halfSpan = minWheelSpan(com);
    if (com.getZ() > 1e-3 && halfSpan > 1e-3) {
      double antiTipAccel =
          ChassisProfile.kGravityMps2 * (halfSpan / com.getZ()) * (1.0 - kMinTipLoadFraction);
      maxPhysicalLinearAccel = Math.min(maxPhysicalLinearAccel, antiTipAccel);
    }

    // When pivoting around an off-center point, bound spin rate to what tire friction and anti-tip
    // can physically hold in circular orbit (omega^2 * r_com <= maxPhysicalLinearAccel) so the
    // pivot point never drifts outward under centrifugal load.
    ChassisVelocities feasibleDesired = desiredSpeeds;
    if (lockPivot && Math.abs(desiredSpeeds.omega) > kEps) {
      double px = centerOfRotation.getX();
      double py = centerOfRotation.getY();
      double rCom = Math.hypot(px - com.getX(), py - com.getY());
      if (rCom > 1e-3) {
        // Reserve ~18% of friction capacity beyond steady centripetal load so the driver retains
        // crisp tangential braking and spin-reversal authority at peak orbit speed.
        double maxPivotOmega = Math.sqrt((0.82 * maxPhysicalLinearAccel) / rCom);
        if (Math.abs(desiredSpeeds.omega) > maxPivotOmega) {
          double vxAtPivot = desiredSpeeds.vx - desiredSpeeds.omega * py;
          double vyAtPivot = desiredSpeeds.vy + desiredSpeeds.omega * px;
          double clampedOmega = Math.copySign(maxPivotOmega, desiredSpeeds.omega);
          feasibleDesired =
              new ChassisVelocities(
                  vxAtPivot + clampedOmega * py, vyAtPivot - clampedOmega * px, clampedOmega);
        }
      }
    }

    // First saturate desired speeds to mechanical wheel free speed (back-EMF at live battery
    // voltage is enforced physically by maxMotorForceNewtons below).
    double maxSpeed = profile.maxModuleSpeedMetersPerSec();
    ChassisVelocities target = desaturateChassisSpeeds(feasibleDesired, maxSpeed, lockPivot);

    // Express the previous setpoint's velocity in the CURRENT robot frame (which rotated by
    // dTheta = prevOmega * dt since last loop). The difference (target - prevInCurrentFrame) / dt
    // is then the exact total physical acceleration in the current body frame, including the
    // centripetal term (omega x v) automatically.
    double prevOmega = prev.chassisSpeeds.omega;
    double dTheta = prevOmega * dt;
    double cosD = Math.cos(dTheta);
    double sinD = Math.sin(dTheta);
    double prevVx = prev.chassisSpeeds.vx * cosD + prev.chassisSpeeds.vy * sinD;
    double prevVy = -prev.chassisSpeeds.vx * sinD + prev.chassisSpeeds.vy * cosD;

    double finalAx;
    double finalAy;
    double finalAlpha;
    double[] loads = prev.wheelNormalLoadsN;
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];

    if (lockPivot) {
      // Split total acceleration into:
      //   1. base (centripetal acceleration already needed to hold prev's orbit around the pivot)
      //   2. delta (coupled linear + angular step from prev to target)
      // Scaling only delta preserves v_pivot = (1 - s) * prev_v_pivot + s * target_v_pivot so a
      // planted pivot (v_pivot == 0) remains mathematically zero even under traction/motor/battery
      // limiting, while WeightTransferModel and tire friction evaluate full (base + s * delta).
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

      double avgRadius = averageWheelRadius();
      double maxPhysicalAlpha =
          (profile.massKg() * maxPhysicalLinearAccel * avgRadius)
              / Math.max(0.5, profile.moiKgM2());
      double trialScale = maxCircleScale(baseAx, baseAy, deltaAx, deltaAy, maxPhysicalLinearAccel);
      if (Math.abs(deltaAlpha) > maxPhysicalAlpha && Math.abs(deltaAlpha) > kEps) {
        trialScale = Math.min(trialScale, maxPhysicalAlpha / Math.abs(deltaAlpha));
      }

      double powerDot = prevVx * deltaAx + prevVy * deltaAy + 0.25 * prevOmega * deltaAlpha;
      boolean chassisIncreasingSpeed = powerDot > 0.25;
      double[] baseFx = new double[4];
      double[] baseFy = new double[4];
      double[] deltaFx = new double[4];
      double[] deltaFy = new double[4];
      double pivotScale = trialScale;

      for (int pass = 0; pass < 3; pass++) {
        double ax = baseAx + pivotScale * deltaAx;
        double ay = baseAy + pivotScale * deltaAy;
        loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);

        double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
        double tipCap = 1.0;
        if (minFrac < kMinTipLoadFraction && Math.hypot(ax, ay) > 0.5) {
          tipCap = Math.max(0.0, pivotScale * (1.0 - (kMinTipLoadFraction - minFrac)));
          loads =
              WeightTransferModel.computeNormalLoads(
                  profile, com, baseAx + tipCap * deltaAx, baseAy + tipCap * deltaAy);
        }

        double[] wheelCap = new double[4];
        double[] wheelGrip = new double[4];
        double totalReqFx = baseReqFx + pivotScale * deltaReqFx;
        double totalReqFy = baseReqFy + pivotScale * deltaReqFy;
        double reqFMag = Math.hypot(totalReqFx, totalReqFy);
        for (int i = 0; i < 4; i++) {
          double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
          wheelGrip[i] = kTractionMargin * mu * loads[i] * gripTrim;
          Rotation2d heading = prev.moduleStates[i].angle;
          double wheelVel = prev.moduleStates[i].velocity;
          double approxLong = totalReqFx * heading.getCos() + totalReqFy * heading.getSin();
          boolean enforceBackEmf =
              chassisIncreasingSpeed
                  && (approxLong * wheelVel) > 0.0
                  && Math.abs(approxLong) > 0.35 * reqFMag;
          double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);
          wheelCap[i] = Math.min(wheelGrip[i], fMotor);
        }

        allocateWrenchByWeights(wheelCap, baseReqFx, baseReqFy, 0.0, baseFx, baseFy);
        allocateWrenchByWeights(wheelCap, deltaReqFx, deltaReqFy, deltaReqTau, deltaFx, deltaFy);

        double nextScale = Math.min(trialScale, tipCap);
        for (int i = 0; i < 4; i++) {
          nextScale =
              Math.min(
                  nextScale,
                  maxCircleScale(baseFx[i], baseFy[i], deltaFx[i], deltaFy[i], wheelGrip[i]));

          Rotation2d heading = prev.moduleStates[i].angle;
          double wheelVel = prev.moduleStates[i].velocity;
          double bLong = baseFx[i] * heading.getCos() + baseFy[i] * heading.getSin();
          double dLong = deltaFx[i] * heading.getCos() + deltaFy[i] * heading.getSin();
          double fTrialX = baseFx[i] + nextScale * deltaFx[i];
          double fTrialY = baseFy[i] + nextScale * deltaFy[i];
          double fTrialMag = Math.hypot(fTrialX, fTrialY);
          double fTrialLong = bLong + nextScale * dLong;
          boolean enforceBackEmf =
              chassisIncreasingSpeed
                  && (fTrialLong * wheelVel) > 0.0
                  && Math.abs(fTrialLong) > 0.35 * fTrialMag;
          double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);
          nextScale = Math.min(nextScale, maxIntervalScale(bLong, dLong, fMotor));
        }
        nextScale = Math.clamp(nextScale, 0.0, 1.0);

        double totalSupplyA = 0.0;
        for (int i = 0; i < 4; i++) {
          Rotation2d heading = prev.moduleStates[i].angle;
          double fLong =
              (baseFx[i] + nextScale * deltaFx[i]) * heading.getCos()
                  + (baseFy[i] + nextScale * deltaFy[i]) * heading.getSin();
          totalSupplyA +=
              profile.estimateSupplyCurrentAmps(fLong, prev.moduleStates[i].velocity, battV);
        }
        if (Double.isFinite(supplyCurrentBudgetA) && totalSupplyA > supplyCurrentBudgetA + kEps) {
          if (powerDot >= -0.05) {
            nextScale *= Math.clamp(supplyCurrentBudgetA / totalSupplyA, 0.0, 1.0);
          }
        }

        boolean converged = Math.abs(nextScale - pivotScale) < 0.01;
        pivotScale = nextScale;
        if (converged) {
          break;
        }
      }

      finalAx = baseAx + pivotScale * deltaAx;
      finalAy = baseAy + pivotScale * deltaAy;
      finalAlpha = pivotScale * deltaAlpha;
    } else {
      double reqAx = (target.vx - prevVx) / dt;
      double reqAy = (target.vy - prevVy) / dt;
      double reqAlpha = (target.omega - prevOmega) / dt;

      // Bound initial trial linear and angular accelerations independently to physical ceilings so
      // sharp heading steps never starve linear path tracking.
      double reqLinAccel = Math.hypot(reqAx, reqAy);
      double linClamp =
          (reqLinAccel > maxPhysicalLinearAccel && reqLinAccel > kEps)
              ? maxPhysicalLinearAccel / reqLinAccel
              : 1.0;
      double avgRadius = averageWheelRadius();
      double maxPhysicalAlpha =
          (profile.massKg() * maxPhysicalLinearAccel * avgRadius)
              / Math.max(0.5, profile.moiKgM2());
      double angClamp =
          (Math.abs(reqAlpha) > maxPhysicalAlpha && Math.abs(reqAlpha) > kEps)
              ? maxPhysicalAlpha / Math.abs(reqAlpha)
              : 1.0;
      reqAx *= linClamp;
      reqAy *= linClamp;
      reqAlpha *= angClamp;

      // 3-pass fixed point with exact Pareto friction-circle allocation:
      //   1. Reserve a modest yaw slice (25% turn-in, 45% spin-braking) so turns stay crisp.
      //   2. Fill the remaining friction circle and motor envelope with linear acceleration.
      //   3. Expand yaw into any leftover grip/motor headroom unused by linear acceleration
      //      (e.g. cruising at speed and snapping a turn gets near-100% yaw torque instantly).
      double linScale = 1.0;
      double angScale = 1.0;
      double fullReqFx = profile.massKg() * reqAx;
      double fullReqFy = profile.massKg() * reqAy;
      double fullReqTau = profile.moiKgM2() * reqAlpha;
      double powerDot = prevVx * reqAx + prevVy * reqAy + 0.25 * prevOmega * reqAlpha;
      boolean chassisIncreasingSpeed = powerDot > 0.25;
      boolean hasLinearReq = Math.hypot(reqAx, reqAy) > 0.25;
      boolean brakingSpin = (prevOmega * reqAlpha) < -0.5;
      double[] tauFx = new double[4];
      double[] tauFy = new double[4];
      double[] linFx = new double[4];
      double[] linFy = new double[4];

      for (int pass = 0; pass < 3; pass++) {
        double ax = reqAx * linScale;
        double ay = reqAy * linScale;

        loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);

        // Anti-tip margin: if any wheel is near lifting, pull linear acceleration back
        // proportionally.
        double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
        double tipCap = 1.0;
        if (minFrac < kMinTipLoadFraction && (Math.hypot(ax, ay) > 0.5)) {
          tipCap = Math.max(0.25, linScale * (1.0 - (kMinTipLoadFraction - minFrac)));
          loads =
              WeightTransferModel.computeNormalLoads(profile, com, reqAx * tipCap, reqAy * tipCap);
        }

        // Compute each wheel's true available force capacity min(tire grip, motor envelope) at the
        // current load distribution (based on linear acceleration so left/right capacity stays
        // symmetric and never injects parasitic yaw torque into linear force allocation).
        double[] wheelCap = new double[4];
        double[] wheelGrip = new double[4];
        for (int i = 0; i < 4; i++) {
          double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
          wheelGrip[i] = kTractionMargin * mu * loads[i] * gripTrim;
          Rotation2d heading = prev.moduleStates[i].angle;
          double wheelVel = prev.moduleStates[i].velocity;
          double approxLong = fullReqFx * heading.getCos() + fullReqFy * heading.getSin();
          double reqFMag = Math.hypot(fullReqFx, fullReqFy);
          boolean enforceBackEmf =
              chassisIncreasingSpeed
                  && (approxLong * wheelVel) > 0.0
                  && Math.abs(approxLong) > 0.35 * reqFMag;
          double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);
          wheelCap[i] = Math.min(wheelGrip[i], fMotor);
        }

        // Step 1: guaranteed yaw grip slice (leaves >= 75% linear cornering grip during hard
        // maneuvers while guaranteeing crisp turn-in and zero-overshoot spin braking).
        // Motor back-EMF is enforced on the combined (lin + tau) force in Steps 2 and 3 so a
        // braking wheel is never falsely zeroed by checking tau alone.
        allocateWrenchByWeights(wheelCap, 0.0, 0.0, fullReqTau, tauFx, tauFy);
        double yawReserveFrac = !hasLinearReq ? 1.0 : (brakingSpin ? 0.60 : 0.25);
        double baseAngScale = 1.0;
        for (int i = 0; i < 4; i++) {
          double fYawCap = wheelGrip[i] * yawReserveFrac;
          double fYawMag = Math.hypot(tauFx[i], tauFy[i]);
          if (fYawMag > fYawCap + kEps && fYawMag > kEps) {
            baseAngScale = Math.min(baseAngScale, fYawCap / fYawMag);
          }
        }
        baseAngScale = Math.clamp(baseAngScale, 0.0, 1.0);

        // Step 2: linear fills the exact remaining friction circle and motor envelope.
        allocateWrenchByWeights(wheelCap, fullReqFx, fullReqFy, 0.0, linFx, linFy);
        double nextLinScale = tipCap;
        for (int i = 0; i < 4; i++) {
          double bx = tauFx[i] * baseAngScale;
          double by = tauFy[i] * baseAngScale;
          nextLinScale =
              Math.min(nextLinScale, maxCircleScale(bx, by, linFx[i], linFy[i], wheelGrip[i]));

          Rotation2d heading = prev.moduleStates[i].angle;
          double wheelVel = prev.moduleStates[i].velocity;
          double bLong = bx * heading.getCos() + by * heading.getSin();
          double dLong = linFx[i] * heading.getCos() + linFy[i] * heading.getSin();
          double fCombX = bx + nextLinScale * linFx[i];
          double fCombY = by + nextLinScale * linFy[i];
          double fCombMag = Math.hypot(fCombX, fCombY);
          double fCombLong = bLong + nextLinScale * dLong;
          boolean enforceBackEmf =
              chassisIncreasingSpeed
                  && (fCombLong * wheelVel) > 0.0
                  && Math.abs(fCombLong) > 0.35 * fCombMag;
          double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);
          nextLinScale = Math.min(nextLinScale, maxIntervalScale(bLong, dLong, fMotor));
        }
        nextLinScale = Math.clamp(nextLinScale, 0.0, 1.0);

        // Battery supply current budget: throttle positive accelerating linear draw first.
        double linSupplyA = 0.0;
        for (int i = 0; i < 4; i++) {
          Rotation2d heading = prev.moduleStates[i].angle;
          double fx = tauFx[i] * baseAngScale + linFx[i] * nextLinScale;
          double fy = tauFy[i] * baseAngScale + linFy[i] * nextLinScale;
          double fLong = fx * heading.getCos() + fy * heading.getSin();
          linSupplyA +=
              profile.estimateSupplyCurrentAmps(fLong, prev.moduleStates[i].velocity, battV);
        }
        if (Double.isFinite(supplyCurrentBudgetA) && linSupplyA > supplyCurrentBudgetA + kEps) {
          if (powerDot >= -0.05) {
            double batteryScale = Math.clamp(supplyCurrentBudgetA / linSupplyA, 0.15, 1.0);
            if (hasLinearReq) {
              nextLinScale *= batteryScale;
            }
          }
        }

        // Step 3: expand yaw into ALL remaining tire grip and motor headroom unused by linear.
        double nextAngScale = 1.0;
        for (int i = 0; i < 4; i++) {
          double lx = linFx[i] * nextLinScale;
          double ly = linFy[i] * nextLinScale;
          nextAngScale =
              Math.min(nextAngScale, maxCircleScale(lx, ly, tauFx[i], tauFy[i], wheelGrip[i]));

          Rotation2d heading = prev.moduleStates[i].angle;
          double wheelVel = prev.moduleStates[i].velocity;
          double lLong = lx * heading.getCos() + ly * heading.getSin();
          double tLong = tauFx[i] * heading.getCos() + tauFy[i] * heading.getSin();
          double fCombX = lx + nextAngScale * tauFx[i];
          double fCombY = ly + nextAngScale * tauFy[i];
          double fCombMag = Math.hypot(fCombX, fCombY);
          double fCombLong = lLong + nextAngScale * tLong;
          boolean enforceBackEmf =
              chassisIncreasingSpeed
                  && (fCombLong * wheelVel) > 0.0
                  && Math.abs(fCombLong) > 0.35 * fCombMag;
          double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);
          nextAngScale = Math.min(nextAngScale, maxIntervalScale(lLong, tLong, fMotor));
        }
        nextAngScale = Math.clamp(Math.max(nextAngScale, baseAngScale), 0.0, 1.0);

        if (!hasLinearReq && !brakingSpin && Double.isFinite(supplyCurrentBudgetA)) {
          double spinSupplyA = 0.0;
          for (int i = 0; i < 4; i++) {
            Rotation2d heading = prev.moduleStates[i].angle;
            double fLong =
                (tauFx[i] * heading.getCos() + tauFy[i] * heading.getSin()) * nextAngScale;
            spinSupplyA +=
                profile.estimateSupplyCurrentAmps(fLong, prev.moduleStates[i].velocity, battV);
          }
          if (spinSupplyA > supplyCurrentBudgetA + kEps && powerDot >= -0.05) {
            nextAngScale *= Math.clamp(supplyCurrentBudgetA / spinSupplyA, 0.15, 1.0);
          }
        }

        boolean converged =
            Math.abs(nextLinScale - linScale) < 0.01 && Math.abs(nextAngScale - angScale) < 0.01;
        linScale = nextLinScale;
        angScale = nextAngScale;
        if (converged) {
          break;
        }
      }

      finalAx = reqAx * linScale;
      finalAy = reqAy * linScale;
      finalAlpha = reqAlpha * angScale;
    }

    // Recompute exact final normal loads and per-wheel wrench at the converged acceleration
    // so feedforward forces are self-consistent and never double-scaled.
    loads = WeightTransferModel.computeNormalLoads(profile, com, finalAx, finalAy);
    double[] finalCap = new double[4];
    for (int i = 0; i < 4; i++) {
      double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
      double fGrip = kTractionMargin * mu * loads[i] * gripTrim;
      Rotation2d heading = prev.moduleStates[i].angle;
      double wheelVel = prev.moduleStates[i].velocity;
      double approxLong = finalAx * heading.getCos() + finalAy * heading.getSin();
      boolean accelerating = (approxLong * wheelVel) > 0.0;
      double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, accelerating);
      finalCap[i] = Math.min(fGrip, fMotor);
    }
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

    // Preserve previous wheel angles when commanding near-zero velocity (prevents idle wheel snap).
    double[] ffNewtons = new double[4];
    double[] ffAccelMps2 = new double[4];
    double finalSupplyA = 0.0;

    for (int i = 0; i < 4; i++) {
      if (Math.abs(nextModules[i].velocity) < 1e-3) {
        nextModules[i] = new SwerveModuleVelocity(0.0, prev.moduleStates[i].angle);
      } else {
        nextModules[i] = nextModules[i].optimize(prev.moduleStates[i].angle);
      }

      // Compute exact longitudinal feedforward force & acceleration along the wheel's rolling axis.
      Rotation2d ang = nextModules[i].angle;
      double fLong = wheelFx[i] * ang.getCos() + wheelFy[i] * ang.getSin();
      ffNewtons[i] = fLong;
      ffAccelMps2[i] = (nextModules[i].velocity - prev.moduleStates[i].velocity) / dt;
      finalSupplyA += profile.estimateSupplyCurrentAmps(fLong, nextModules[i].velocity, battV);
    }

    return new SwerveSetpoint(
        nextChassis, nextModules, ffNewtons, ffAccelMps2, loads, finalSupplyA);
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

  private static double maxIntervalScale(double bLong, double dLong, double cap) {
    if (Math.abs(bLong + dLong) <= cap + kEps || Math.abs(dLong) <= kEps) {
      return 1.0;
    }
    if (Math.abs(bLong) <= cap) {
      double limit = dLong > 0.0 ? cap : -cap;
      return Math.clamp((limit - bLong) / dLong, 0.0, 1.0);
    }
    return (bLong * dLong < 0.0) ? Math.clamp(-bLong / dLong, 0.0, 1.0) : 0.0;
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
  private double averageWheelRadius() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      sum += Math.hypot(loc.getX(), loc.getY());
    }
    return sum * 0.25;
  }

  private double minWheelSpan(Translation3d com) {
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double minY = Double.POSITIVE_INFINITY;
    double maxY = Double.NEGATIVE_INFINITY;
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      minX = Math.min(minX, loc.getX());
      maxX = Math.max(maxX, loc.getX());
      minY = Math.min(minY, loc.getY());
      maxY = Math.max(maxY, loc.getY());
    }
    double marginX = Math.min(maxX - com.getX(), com.getX() - minX);
    double marginY = Math.min(maxY - com.getY(), com.getY() - minY);
    return Math.max(0.05, Math.min(marginX, marginY));
  }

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
