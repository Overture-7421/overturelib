// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private pure wheel-force allocation, azimuth velocity feedforward, and pivot
 * discretization math helpers for {@link SwerveSetpointGenerator}.
 */
final class WheelForceMath {
  private static final double kEps = 1e-6;
  private static final double kMinWheelSpeedSqForAzimuthFf = 0.0025;
  private static final double kAzimuthFfDamping = 0.01;

  /** Utility class; not instantiable. */
  private WheelForceMath() {}

  /**
   * Computes per-wheel combined tire-friction and motor-stator force limits in Newtons.
   *
   * @param loads per-wheel normal forces, in Newtons
   * @param mu active tire-carpet friction coefficient
   * @param perWheelGripScale optional per-wheel TCS trim in {@code (0, 1]} (nullable)
   * @param tractionMargin safety margin multiplying {@code mu * N}
   * @param statorForceLimit single-wheel stator force ceiling, in Newtons
   * @param outCaps 4-element output receiving per-wheel force limits in Newtons
   */
  static void computeWheelForceCaps(
      double[] loads,
      double mu,
      double[] perWheelGripScale,
      double tractionMargin,
      double statorForceLimit,
      double[] outCaps) {
    for (int i = 0; i < 4; i++) {
      double gripTrim = perWheelGripScale != null ? perWheelGripScale[i] : 1.0;
      double grip = tractionMargin * mu * loads[i] * gripTrim;
      outCaps[i] = Math.min(grip, statorForceLimit);
    }
  }

  /**
   * Distributes required planar force {@code (reqFx, reqFy)} and yaw torque {@code reqTau} across
   * four swerve corners proportionally to {@code weights}.
   *
   * @param moduleLocations 4 wheel positions in robot frame, in meters
   * @param weights per-wheel force weights (non-negative)
   * @param reqFx required robot-frame X force, in Newtons
   * @param reqFy required robot-frame Y force, in Newtons
   * @param reqTau required yaw torque, in N*m
   * @param outFx 4-element output receiving per-wheel X forces, in Newtons
   * @param outFy 4-element output receiving per-wheel Y forces, in Newtons
   */
  static void allocateWrenchByWeights(
      Translation2d[] moduleLocations,
      double[] weights,
      double reqFx,
      double reqFy,
      double reqTau,
      double[] outFx,
      double[] outFy) {
    double sumW = 0.0;
    double sumWR2 = 0.0;
    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, weights[i]);
      Translation2d loc = moduleLocations[i];
      double r2 = loc.getX() * loc.getX() + loc.getY() * loc.getY();
      sumW += w;
      sumWR2 += w * r2;
    }

    for (int i = 0; i < 4; i++) {
      double w = Math.max(0.0, weights[i]);
      double frac = sumW > kEps ? w / sumW : 0.25;
      Translation2d loc = moduleLocations[i];
      double rotCoeff = sumWR2 > kEps ? (w / sumWR2) * reqTau : 0.0;
      outFx[i] = frac * reqFx - rotCoeff * loc.getY();
      outFy[i] = frac * reqFy + rotCoeff * loc.getX();
    }
  }

  /**
   * Projects a 2D vector {@code (fx, fy)} onto unit direction {@code (dirX, dirY)}.
   *
   * @param fx X force component, in Newtons
   * @param fy Y force component, in Newtons
   * @param dirX unit direction X component
   * @param dirY unit direction Y component
   * @return signed longitudinal force along direction, in Newtons
   */
  static double projectAlong(double fx, double fy, double dirX, double dirY) {
    return fx * dirX + fy * dirY;
  }

  /**
   * Projects a 2D force vector onto a wheel's rolling axis angle.
   *
   * @param fx robot-frame X force, in Newtons
   * @param fy robot-frame Y force, in Newtons
   * @param wheelAngle optimized wheel steer angle
   * @return signed longitudinal rolling force, in Newtons
   */
  static double longitudinalForce(double fx, double fy, Rotation2d wheelAngle) {
    return fx * wheelAngle.getCos() + fy * wheelAngle.getSin();
  }

  /**
   * Computes exact damped analytical azimuth angular velocity feedforward from wheel planar
   * velocity {@code (ux, uy)} and acceleration {@code (dux, duy)}.
   *
   * @param ux wheel X velocity in robot frame, in m/s
   * @param uy wheel Y velocity in robot frame, in m/s
   * @param dux wheel X acceleration in robot frame, in m/s^2
   * @param duy wheel Y acceleration in robot frame, in m/s^2
   * @param maxAzRadS azimuth angular velocity clamp, in rad/s
   * @return clamped azimuth angular velocity feedforward, in rad/s
   */
  static double computeAzimuthVelocityRadPerSec(
      double ux, double uy, double dux, double duy, double maxAzRadS) {
    double uSq = ux * ux + uy * uy;
    if (uSq <= kMinWheelSpeedSqForAzimuthFf) {
      return 0.0;
    }
    double rawAzOmega = (ux * duy - uy * dux) / (uSq + kAzimuthFfDamping);
    return MathUtil.clamp(rawAzOmega, -maxAzRadS, maxAzRadS);
  }

  /**
   * Discretizes chassis velocities over {@code dt}, optionally around an off-center pivot so the
   * pivot point stays planted without second-order skew.
   *
   * @param nextChassis target chassis-center velocities
   * @param pivot off-center pivot point in robot frame, in meters
   * @param lockPivot {@code true} to discretize at {@code pivot}
   * @param dt step duration, in seconds
   * @return discretized chassis-center velocities for wheel kinematics
   */
  static ChassisSpeeds discretizeChassisSpeeds(
      ChassisSpeeds nextChassis, Translation2d pivot, boolean lockPivot, double dt) {
    if (!lockPivot) {
      return ChassisSpeeds.discretize(nextChassis, dt);
    }
    double px = pivot.getX();
    double py = pivot.getY();
    ChassisSpeeds atPivot =
        new ChassisSpeeds(
            nextChassis.vxMetersPerSecond - nextChassis.omegaRadiansPerSecond * py,
            nextChassis.vyMetersPerSecond + nextChassis.omegaRadiansPerSecond * px,
            nextChassis.omegaRadiansPerSecond);
    ChassisSpeeds discPivot = ChassisSpeeds.discretize(atPivot, dt);
    return new ChassisSpeeds(
        discPivot.vxMetersPerSecond + discPivot.omegaRadiansPerSecond * py,
        discPivot.vyMetersPerSecond - discPivot.omegaRadiansPerSecond * px,
        discPivot.omegaRadiansPerSecond);
  }
}
