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

    // First saturate desired speeds to achievable wheel free speed at current battery voltage.
    double maxSpeed =
        profile.maxModuleSpeedMetersPerSec()
            * Math.min(1.0, battV / profile.driveMotor().nominalVoltage);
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
    // Reserve at least 65% of the friction budget for translation when translating and turning.
    double alphaCap = reqLinAccel > 1.0 ? 0.55 * maxPhysicalAlpha : maxPhysicalAlpha;
    reqAlpha = Math.clamp(reqAlpha, -alphaCap, alphaCap);

    // 2-pass fixed point: pass 1 evaluates weight transfer & limits at trial accel; pass 2
    // refines with the scaled accel so load transfer and force allocation are self-consistent.
    double scale = 1.0;
    double lastStepFactor = 1.0;
    double[] loads = prev.wheelNormalLoadsN;
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];
    double estSupplyA = 0.0;

    for (int pass = 0; pass < 2; pass++) {
      double ax = reqAx * scale;
      double ay = reqAy * scale;
      double alpha = reqAlpha * scale;

      loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);

      // Anti-tip margin: if any wheel is near lifting, pull acceleration back proportionally.
      double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
      if (minFrac < kMinTipLoadFraction && (Math.hypot(ax, ay) > 0.5)) {
        double tipScale = Math.max(0.25, 1.0 - (kMinTipLoadFraction - minFrac));
        scale *= tipScale;
        ax = reqAx * scale;
        ay = reqAy * scale;
        alpha = reqAlpha * scale;
        loads = WeightTransferModel.computeNormalLoads(profile, com, ax, ay);
      }

      // Allocate total required planar wrench (m*ax, m*ay, Iz*alpha) across
      // the 4 wheels weighted proportionally to each wheel's normal load N_i.
      double reqFx = profile.massKg() * ax;
      double reqFy = profile.massKg() * ay;
      double reqTau = profile.moiKgM2() * alpha;
      allocateWrenchByNormalLoad(loads, reqFx, reqFy, reqTau, wheelFx, wheelFy);

      // Compute tightest per-wheel friction + motor-envelope scale factor.
      double tightestWheelScale = 1.0;
      double totalSupplyA = 0.0;
      for (int i = 0; i < 4; i++) {
        double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
        double fGrip = mu * loads[i] * gripTrim;
        double fMag = Math.hypot(wheelFx[i], wheelFy[i]);

        // Project wheel force onto current wheel heading to distinguish accelerating vs braking.
        Rotation2d heading = prev.moduleStates[i].angle;
        double fLong = wheelFx[i] * heading.getCos() + wheelFy[i] * heading.getSin();
        double wheelVel = prev.moduleStates[i].velocity;
        boolean accelerating = (fLong * wheelVel) >= 0.0;
        double fMotor = profile.maxMotorForceNewtons(wheelVel, battV, accelerating);

        double fLimit = Math.min(fGrip, fMotor);
        if (fMag > fLimit + kEps && fMag > kEps) {
          tightestWheelScale = Math.min(tightestWheelScale, fLimit / fMag);
        }
        totalSupplyA += profile.estimateSupplyCurrentAmps(fLong, wheelVel, battV);
      }

      // Battery supply current budget: only throttles positive accelerating power draw.
      double batteryScale = 1.0;
      if (Double.isFinite(supplyCurrentBudgetA) && totalSupplyA > supplyCurrentBudgetA + kEps) {
        // Only apply battery budget when the requested step is actually adding kinetic energy.
        double powerDot = prevVx * reqAx + prevVy * reqAy + 0.25 * prevOmega * reqAlpha;
        if (powerDot >= -0.05) {
          batteryScale = Math.clamp(supplyCurrentBudgetA / totalSupplyA, 0.15, 1.0);
        }
      }

      double stepFactor = Math.min(tightestWheelScale, batteryScale);
      lastStepFactor = stepFactor;
      scale = Math.clamp(scale * stepFactor, 0.0, 1.0);
      estSupplyA = totalSupplyA * stepFactor;
      if (stepFactor > 0.995) {
        break;
      }
    }

    // Build the feasible chassis velocity and corresponding module states.
    ChassisVelocities nextChassis =
        new ChassisVelocities(
            prevVx + reqAx * scale * dt,
            prevVy + reqAy * scale * dt,
            prevOmega + reqAlpha * scale * dt);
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
        // Guard azimuth slew: limit angle step per loop so drive torque doesn't fight a sideways
        // wheel.
        double dAngle = nextModules[i].angle.minus(prev.moduleStates[i].angle).getRadians();
        double maxStep = profile.maxAzimuthRadPerSec() * dt;
        if (Math.abs(dAngle) > maxStep) {
          Rotation2d limitedAngle =
              prev.moduleStates[i].angle.plus(new Rotation2d(Math.copySign(maxStep, dAngle)));
          double cosAlign = Math.max(0.0, Math.cos(dAngle - Math.copySign(maxStep, dAngle)));
          nextModules[i] =
              new SwerveModuleVelocity(nextModules[i].velocity * cosAlign, limitedAngle);
        }
      }

      // Compute exact longitudinal feedforward force & acceleration along the wheel's rolling axis.
      // wheelFx/Fy already reflect the trial `scale` entering the last pass; only apply the final
      // pass's `lastStepFactor` so feedforward is never double-scaled by `scale`.
      Rotation2d ang = nextModules[i].angle;
      double fLong = (wheelFx[i] * ang.getCos() + wheelFy[i] * ang.getSin()) * lastStepFactor;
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

  private void allocateWrenchByNormalLoad(
      double[] loads, double reqFx, double reqFy, double reqTau, double[] outFx, double[] outFy) {
    double sumW = 0.0;
    double sumWR2 = 0.0;
    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, loads[i]);
      Translation2d loc = profile.moduleLocation(i);
      double r2 = loc.getX() * loc.getX() + loc.getY() * loc.getY();
      sumW += w;
      sumWR2 += w * r2;
    }

    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, loads[i]);
      double frac = sumW > kEps ? w / sumW : 0.25;
      Translation2d loc = profile.moduleLocation(i);
      double rotCoeff = sumWR2 > kEps ? (w / sumWR2) * reqTau : 0.0;
      outFx[i] = frac * reqFx - rotCoeff * loc.getY();
      outFy[i] = frac * reqFy + rotCoeff * loc.getX();
    }
  }
}
