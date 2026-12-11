// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Package-private builder that integrates converged chassis accelerations into the next feasible
 * {@link SwerveSetpoint}, resolving per-wheel longitudinal forces, azimuth velocity feedforward,
 * and idle wheel angle retention.
 */
final class SetpointBuilder {
  /** Bundled per-wheel tire forces and normal loads for setpoint assembly. */
  private record ForceSnapshot(double[] fx, double[] fy, double[] loads) {}

  /** Bundled next/desired chassis kinematics for setpoint assembly. */
  private record MotionSnapshot(
      ChassisSpeeds nextChassis,
      ChassisSpeeds discretized,
      SwerveModuleState[] nextModules,
      SwerveModuleState[] desiredModules,
      double[] solvedAccel) {}

  private final ChassisProfile profile;
  private final SwerveDriveKinematics kinematics;
  private final Translation2d[] moduleLocations;

  /**
   * Constructs a setpoint builder for {@code profile} and {@code kinematics}.
   *
   * @param profile physical drivetrain specification
   * @param kinematics matching 4-module swerve kinematics
   */
  SetpointBuilder(ChassisProfile profile, SwerveDriveKinematics kinematics) {
    this.profile = profile;
    this.kinematics = kinematics;
    this.moduleLocations = profile.moduleLocations();
  }

  /**
   * Integrates {@code solvedAccel = [ax, ay, alpha]} over {@code ctx.dt()} into a complete {@link
   * SwerveSetpoint}.
   *
   * @param prev previous feasible setpoint
   * @param desiredTarget desaturated target robot-relative chassis velocities
   * @param prevVx previous forward velocity rotated into current robot frame, in m/s
   * @param prevVy previous leftward velocity rotated into current robot frame, in m/s
   * @param prevOmega previous yaw velocity, in rad/s
   * @param solvedAccel 3-element array {@code [finalAx, finalAy, finalAlpha]}
   * @param ctx shared physical constraint context
   * @param maxSpeed maximum wheel linear speed, in m/s
   * @param lockPivot {@code true} when pivoting around {@code centerOfRotation}
   * @param centerOfRotation robot-frame pivot point, in meters
   * @return finalized feasible {@link SwerveSetpoint}
   */
  SwerveSetpoint build(
      SwerveSetpoint prev,
      ChassisSpeeds desiredTarget,
      double prevVx,
      double prevVy,
      double prevOmega,
      double[] solvedAccel,
      SolverContext ctx,
      double maxSpeed,
      boolean lockPivot,
      Translation2d centerOfRotation) {
    double finalAx = solvedAccel[0];
    double finalAy = solvedAccel[1];
    double finalAlpha = solvedAccel[2];

    double[] loads = WeightTransferModel.computeNormalLoads(profile, ctx.com(), finalAx, finalAy);
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];
    allocateFinalForces(loads, finalAx, finalAy, finalAlpha, ctx, wheelFx, wheelFy);

    ChassisSpeeds nextChassis =
        new ChassisSpeeds(
            prevVx + finalAx * ctx.dt(),
            prevVy + finalAy * ctx.dt(),
            prevOmega + finalAlpha * ctx.dt());
    ChassisSpeeds discretized =
        WheelForceMath.discretizeChassisSpeeds(nextChassis, centerOfRotation, lockPivot, ctx.dt());
    SwerveModuleState[] nextModules = kinematics.toSwerveModuleStates(discretized);
    SwerveDriveKinematics.desaturateWheelSpeeds(nextModules, maxSpeed);
    SwerveModuleState[] desiredModules =
        lockPivot ? null : kinematics.toSwerveModuleStates(desiredTarget);

    return assembleModuleFeedforwards(
        prev,
        new MotionSnapshot(nextChassis, discretized, nextModules, desiredModules, solvedAccel),
        new ForceSnapshot(wheelFx, wheelFy, loads),
        ctx);
  }

  /** Computes normal-load-weighted 2D tire forces for the converged chassis acceleration. */
  private void allocateFinalForces(
      double[] loads,
      double finalAx,
      double finalAy,
      double finalAlpha,
      SolverContext ctx,
      double[] wheelFx,
      double[] wheelFy) {
    double[] finalCap = new double[4];
    WheelForceMath.computeWheelForceCaps(
        loads,
        ctx.mu(),
        ctx.perWheelGripScale(),
        SwerveSetpointGenerator.kTractionMargin,
        ctx.statorForceLimit(),
        finalCap);
    WheelForceMath.allocateWrenchByWeights(
        moduleLocations,
        finalCap,
        profile.massKg() * finalAx,
        profile.massKg() * finalAy,
        profile.moiKgM2() * finalAlpha,
        wheelFx,
        wheelFy);
  }

  /** Optimizes wheel angles, computes analytical azimuth velocity FF, and sums supply draw. */
  private SwerveSetpoint assembleModuleFeedforwards(
      SwerveSetpoint prev, MotionSnapshot motion, ForceSnapshot forces, SolverContext ctx) {
    double dt = ctx.dt();
    double maxAzRadS = profile.maxAzimuthRadPerSec();
    double[] ffNewtons = new double[4];
    double[] ffAccelMps2 = new double[4];
    double[] azimuthVelRadPerSec = new double[4];
    double finalSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      WheelForceMath.ReversalSafeWheel safe =
          WheelForceMath.optimizeReversalSafe(
              motion.nextModules[i],
              prev.moduleStates[i],
              motion.desiredModules != null ? motion.desiredModules[i] : null,
              maxAzRadS * dt);
      motion.nextModules[i] = safe.state();
      azimuthVelRadPerSec[i] =
          computeAzimuthRate(safe, prev.moduleStates[i], motion, moduleLocations[i], maxAzRadS, dt);
      ffNewtons[i] =
          WheelForceMath.longitudinalForce(forces.fx[i], forces.fy[i], motion.nextModules[i].angle);
      double speed = motion.nextModules[i].speedMetersPerSecond;
      ffAccelMps2[i] = (speed - prev.moduleStates[i].speedMetersPerSecond) / dt;
      finalSupplyA += profile.estimateSupplyCurrentAmps(ffNewtons[i], speed, ctx.battV());
    }
    return new SwerveSetpoint(
        motion.nextChassis,
        motion.nextModules,
        ffNewtons,
        ffAccelMps2,
        forces.loads,
        finalSupplyA,
        azimuthVelRadPerSec);
  }

  /** Computes azimuth velocity feedforward, using direct geodesic rate when detour-clamped. */
  private static double computeAzimuthRate(
      WheelForceMath.ReversalSafeWheel safe,
      SwerveModuleState prevState,
      MotionSnapshot motion,
      Translation2d loc,
      double maxAzRadS,
      double dt) {
    if (safe.detourPrevented()) {
      return safe.state().angle.minus(prevState.angle).getRadians() / dt;
    }
    double bodyDvX =
        motion.solvedAccel[0]
            + motion.nextChassis.omegaRadiansPerSecond * motion.nextChassis.vyMetersPerSecond;
    double bodyDvY =
        motion.solvedAccel[1]
            - motion.nextChassis.omegaRadiansPerSecond * motion.nextChassis.vxMetersPerSecond;
    return WheelForceMath.computeAzimuthVelocityRadPerSec(
        motion.discretized.vxMetersPerSecond
            - motion.discretized.omegaRadiansPerSecond * loc.getY(),
        motion.discretized.vyMetersPerSecond
            + motion.discretized.omegaRadiansPerSecond * loc.getX(),
        bodyDvX - motion.solvedAccel[2] * loc.getY(),
        bodyDvY + motion.solvedAccel[2] * loc.getX(),
        maxAzRadS);
  }
}
