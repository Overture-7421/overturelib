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
    double dt = Math.clamp(dtSeconds, 1e-3, 0.1);
    double battV = Math.clamp(batteryVoltageV, 6.0, 14.0);
    double mu = Math.clamp(currentCoF, 0.3, 1.8);
    Translation3d com = profile.currentCenterOfMass();

    // First saturate desired speeds to mechanical wheel free speed (back-EMF at live battery
    // voltage is enforced physically by maxMotorForceNewtons below).
    double maxSpeed = profile.maxModuleSpeedMetersPerSec();
    ChassisVelocities target = desaturateChassisSpeeds(desiredSpeeds, maxSpeed);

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

    double reqAx = (target.vx - prevVx) / dt;
    double reqAy = (target.vy - prevVy) / dt;
    double reqAlpha = (target.omega - prevOmega) / dt;

    // Bound initial trial linear and angular accelerations independently to physical ceilings so a
    // sharp heading step (e.g. +3 rad/s in 20 ms = 150 rad/s^2) never explodes reqTau and starves
    // linear path tracking.
    double maxPhysicalLinearAccel = mu * ChassisProfile.kGravityMps2;
    double halfSpan = minWheelSpan(com);
    if (com.getZ() > 1e-3 && halfSpan > 1e-3) {
      double antiTipAccel =
          ChassisProfile.kGravityMps2 * (halfSpan / com.getZ()) * (1.0 - kMinTipLoadFraction);
      maxPhysicalLinearAccel = Math.min(maxPhysicalLinearAccel, antiTipAccel);
    }
    double reqLinAccel = Math.hypot(reqAx, reqAy);
    if (reqLinAccel > maxPhysicalLinearAccel && reqLinAccel > kEps) {
      double linClamp = maxPhysicalLinearAccel / reqLinAccel;
      reqAx *= linClamp;
      reqAy *= linClamp;
    }
    double avgRadius = averageWheelRadius();
    double maxPhysicalAlpha =
        (profile.massKg() * maxPhysicalLinearAccel * avgRadius) / Math.max(0.5, profile.moiKgM2());
    reqAlpha = Math.clamp(reqAlpha, -maxPhysicalAlpha, maxPhysicalAlpha);

    // 3-pass fixed point: each pass evaluates weight transfer at the current linScale, allocates
    // the FULL requested wrench by each wheel's true capacity min(tire grip, motor limit), and
    // solves directly for the feasible scale (allowing linScale to recover upward if pass 0's
    // trial acceleration overestimated weight transfer).
    double linScale = 1.0;
    double angScale = 1.0;
    double[] loads = prev.wheelNormalLoadsN;
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];
    double fullReqFx = profile.massKg() * reqAx;
    double fullReqFy = profile.massKg() * reqAy;
    double fullReqTau = profile.moiKgM2() * reqAlpha;
    double powerDot = prevVx * reqAx + prevVy * reqAy + 0.25 * prevOmega * reqAlpha;
    boolean chassisIncreasingSpeed = powerDot > 0.25;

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
      // current load distribution, then allocate the FULL requested linear wrench by capacity.
      // Only enforce back-EMF voltage limiting when the chassis is actively speeding up along that
      // wheel so a fast-spinning outside wheel never zeroes out cornering or braking acceleration.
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
      allocateWrenchByWeights(wheelCap, fullReqFx, fullReqFy, 0.0, wheelFx, wheelFy);

      double nextLinScale = tipCap;
      for (int i = 0; i < 4; i++) {
        double fGrip = wheelGrip[i];
        double fMag = Math.hypot(wheelFx[i], wheelFy[i]);
        Rotation2d heading = prev.moduleStates[i].angle;
        double fLong = wheelFx[i] * heading.getCos() + wheelFy[i] * heading.getSin();
        double wheelVel = prev.moduleStates[i].velocity;
        double fLongAbs = Math.abs(fLong);
        boolean enforceBackEmf =
            chassisIncreasingSpeed && (fLong * wheelVel) > 0.0 && fLongAbs > 0.35 * fMag;
        double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, enforceBackEmf);

        if (fMag > fGrip + kEps && fMag > kEps) {
          nextLinScale = Math.min(nextLinScale, fGrip / fMag);
        }
        if (fLongAbs > fMotor + kEps && fLongAbs > kEps) {
          nextLinScale = Math.min(nextLinScale, fMotor / fLongAbs);
        }
      }
      nextLinScale = Math.clamp(nextLinScale, 0.0, 1.0);

      // Battery supply current budget evaluated at the traction/motor-feasible linear force:
      // only throttles positive accelerating power draw, never braking.
      double totalSupplyA = 0.0;
      for (int i = 0; i < 4; i++) {
        Rotation2d heading = prev.moduleStates[i].angle;
        double fLong =
            (wheelFx[i] * heading.getCos() + wheelFy[i] * heading.getSin()) * nextLinScale;
        totalSupplyA +=
            profile.estimateSupplyCurrentAmps(fLong, prev.moduleStates[i].velocity, battV);
      }
      if (Double.isFinite(supplyCurrentBudgetA) && totalSupplyA > supplyCurrentBudgetA + kEps) {
        if (powerDot >= -0.05) {
          double batteryScale = Math.clamp(supplyCurrentBudgetA / totalSupplyA, 0.15, 1.0);
          nextLinScale *= batteryScale;
        }
      }

      // Now allocate combined (scaled linear + full requested angular) wrench and solve for
      // angScale independently so yaw torque never starves linear path tracking.
      allocateWrenchByWeights(
          wheelCap,
          fullReqFx * nextLinScale,
          fullReqFy * nextLinScale,
          fullReqTau,
          wheelFx,
          wheelFy);
      double nextAngScale = 1.0;
      for (int i = 0; i < 4; i++) {
        double fGrip = wheelGrip[i];
        double fMag = Math.hypot(wheelFx[i], wheelFy[i]);
        if (fMag > fGrip + kEps && fMag > kEps) {
          nextAngScale = Math.min(nextAngScale, Math.max(0.25, fGrip / fMag));
        }
      }
      nextAngScale = Math.clamp(nextAngScale, 0.0, 1.0);

      boolean converged =
          Math.abs(nextLinScale - linScale) < 0.01 && Math.abs(nextAngScale - angScale) < 0.01;
      linScale = nextLinScale;
      angScale = nextAngScale;
      if (converged) {
        break;
      }
    }

    // Recompute exact final normal loads and per-wheel wrench at the converged (linScale, angScale)
    // so feedforward forces are self-consistent and never double-scaled.
    double finalAx = reqAx * linScale;
    double finalAy = reqAy * linScale;
    double finalAlpha = reqAlpha * angScale;
    loads = WeightTransferModel.computeNormalLoads(profile, com, finalAx, finalAy);
    double[] finalCap = new double[4];
    for (int i = 0; i < 4; i++) {
      double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
      double fGrip = kTractionMargin * mu * loads[i] * gripTrim;
      Rotation2d heading = prev.moduleStates[i].angle;
      double wheelVel = prev.moduleStates[i].velocity;
      double approxLong = finalAx * heading.getCos() + finalAy * heading.getSin();
      boolean accelerating = (approxLong * wheelVel) >= 0.0;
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

    // Build the feasible chassis velocity and corresponding module states.
    ChassisVelocities nextChassis =
        new ChassisVelocities(
            prevVx + finalAx * dt, prevVy + finalAy * dt, prevOmega + finalAlpha * dt);
    SwerveModuleVelocity[] nextModules =
        kinematics.toSwerveModuleVelocities(nextChassis.discretize(dt));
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

  private ChassisVelocities desaturateChassisSpeeds(ChassisVelocities desired, double maxSpeed) {
    SwerveModuleVelocity[] raw = kinematics.toSwerveModuleVelocities(desired);
    double highest = 0.0;
    for (SwerveModuleVelocity m : raw) {
      highest = Math.max(highest, Math.abs(m.velocity));
    }
    if (highest <= maxSpeed || highest < kEps) {
      return desired;
    }
    // Give translation priority when combined translation + high rotation exceeds max wheel speed
    // (preserving a minimum rotation floor so turns still complete crisply).
    double transMag = Math.hypot(desired.vx, desired.vy);
    double avgRadius = averageWheelRadius();
    if (transMag > kEps && Math.abs(desired.omega) > kEps && avgRadius > kEps) {
      double clampedTrans = Math.min(transMag, maxSpeed);
      double transScale = clampedTrans / transMag;
      double freeOmega = Math.max(0.0, maxSpeed - clampedTrans) / avgRadius;
      double minOmegaFloor = 3.5;
      double allowedOmega = Math.max(freeOmega, Math.min(Math.abs(desired.omega), minOmegaFloor));
      ChassisVelocities prioritized =
          new ChassisVelocities(
              desired.vx * transScale,
              desired.vy * transScale,
              Math.copySign(Math.min(Math.abs(desired.omega), allowedOmega), desired.omega));
      SwerveModuleVelocity[] check = kinematics.toSwerveModuleVelocities(prioritized);
      double checkMax = 0.0;
      for (SwerveModuleVelocity m : check) {
        checkMax = Math.max(checkMax, Math.abs(m.velocity));
      }
      if (checkMax <= maxSpeed || checkMax < kEps) {
        return prioritized;
      }
      double s = maxSpeed / checkMax;
      return new ChassisVelocities(prioritized.vx * s, prioritized.vy * s, prioritized.omega * s);
    }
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
