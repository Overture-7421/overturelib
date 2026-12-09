// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.geometry.Rotation2d;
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
  private static final double kIdleWheelSpeedMps = 1e-3;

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

    return assembleModuleFeedforwards(
        prev, nextChassis, discretized, nextModules, wheelFx, wheelFy, loads, solvedAccel, ctx);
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
      SwerveSetpoint prev,
      ChassisSpeeds nextChassis,
      ChassisSpeeds discretized,
      SwerveModuleState[] nextModules,
      double[] wheelFx,
      double[] wheelFy,
      double[] loads,
      double[] solvedAccel,
      SolverContext ctx) {
    double bodyDvX =
        solvedAccel[0] + nextChassis.omegaRadiansPerSecond * nextChassis.vyMetersPerSecond;
    double bodyDvY =
        solvedAccel[1] - nextChassis.omegaRadiansPerSecond * nextChassis.vxMetersPerSecond;
    double maxAzRadS = profile.maxAzimuthRadPerSec();
    double[] ffNewtons = new double[4];
    double[] ffAccelMps2 = new double[4];
    double[] azimuthVelRadPerSec = new double[4];
    double finalSupplyA = 0.0;

    for (int i = 0; i < 4; i++) {
      nextModules[i] = optimizeOrHoldIdle(nextModules[i], prev.moduleStates[i].angle);
      Translation2d loc = moduleLocations[i];
      azimuthVelRadPerSec[i] =
          WheelForceMath.computeAzimuthVelocityRadPerSec(
              discretized.vxMetersPerSecond - discretized.omegaRadiansPerSecond * loc.getY(),
              discretized.vyMetersPerSecond + discretized.omegaRadiansPerSecond * loc.getX(),
              bodyDvX - solvedAccel[2] * loc.getY(),
              bodyDvY + solvedAccel[2] * loc.getX(),
              maxAzRadS);
      double fLong = WheelForceMath.longitudinalForce(wheelFx[i], wheelFy[i], nextModules[i].angle);
      ffNewtons[i] = fLong;
      double speed = nextModules[i].speedMetersPerSecond;
      double prevSpeed = prev.moduleStates[i].speedMetersPerSecond;
      ffAccelMps2[i] = (speed - prevSpeed) / ctx.dt();
      finalSupplyA += profile.estimateSupplyCurrentAmps(fLong, speed, ctx.battV());
    }

    return new SwerveSetpoint(
        nextChassis, nextModules, ffNewtons, ffAccelMps2, loads, finalSupplyA, azimuthVelRadPerSec);
  }

  /** Holds previous steer angle at standstill or optimizes {@code state} in place against it. */
  private static SwerveModuleState optimizeOrHoldIdle(
      SwerveModuleState state, Rotation2d prevAngle) {
    if (Math.abs(state.speedMetersPerSecond) < kIdleWheelSpeedMps) {
      return new SwerveModuleState(0.0, prevAngle);
    }
    state.optimize(prevAngle);
    return state;
  }
}
