// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;

/**
 * Pure stateless kinematics for computing off-center shooter position/velocity and first- and
 * second-order target bearing derivatives (field aim rate, turret aim rate, field aim
 * acceleration).
 *
 * <p>All quantities are SI in the WPILib field frame (meters, m/s, m/s^2, radians, rad/s, rad/s^2,
 * CCW positive). Robot-frame offsets are +X forward, +Y left.
 */
public final class AimRateMath {
  private static final double kMinRateRangeSqMeters = 1e-9;
  private static final double kMinAccelRangeSqMeters = 1e-4;

  /** Utility class; not instantiable. */
  private AimRateMath() {}

  /**
   * Computes the field-relative position of a shooter or turret pivot offset from the robot center.
   *
   * @param robotPose current field-relative robot pose
   * @param robotToShooter shooter offset in robot coordinates (+X forward, +Y left), in meters
   * @return field-relative shooter location, in meters
   */
  public static Translation2d shooterLocation(Pose2d robotPose, Translation2d robotToShooter) {
    Objects.requireNonNull(robotPose, "robotPose");
    Objects.requireNonNull(robotToShooter, "robotToShooter");
    return robotPose.getTranslation().plus(robotToShooter.rotateBy(robotPose.getRotation()));
  }

  /**
   * Computes the field-relative velocity of an off-center shooter ({@code v_chassis + omega x r}).
   *
   * @param robotPose current field-relative robot pose
   * @param fieldRelativeSpeed field-relative chassis velocities
   * @param robotToShooter shooter offset in robot coordinates (+X forward, +Y left), in meters
   * @return field-relative shooter velocity with {@code omega} equal to chassis {@code omega}
   */
  public static ChassisSpeeds shooterVelocity(
      Pose2d robotPose, ChassisSpeeds fieldRelativeSpeed, Translation2d robotToShooter) {
    Objects.requireNonNull(robotPose, "robotPose");
    Objects.requireNonNull(fieldRelativeSpeed, "fieldRelativeSpeed");
    Objects.requireNonNull(robotToShooter, "robotToShooter");
    Translation2d r = robotToShooter.rotateBy(robotPose.getRotation());
    double omega = fieldRelativeSpeed.omegaRadiansPerSecond;
    return new ChassisSpeeds(
        fieldRelativeSpeed.vxMetersPerSecond - omega * r.getY(),
        fieldRelativeSpeed.vyMetersPerSecond + omega * r.getX(),
        omega);
  }

  /**
   * Computes the desired field heading pointing {@code robotFaceOffset} from {@code
   * shooterLocation} directly toward {@code aimPoint}.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param aimPoint field-relative target (or virtual target), in meters
   * @param robotFaceOffset heading offset of the shooting robot face (e.g. {@code Rotation2d.kPi}
   *     for a rear shooter)
   * @param fallbackHeading heading returned when distance is near zero
   * @return desired field-relative robot heading
   */
  public static Rotation2d fieldAimHeading(
      Translation2d shooterLocation,
      Translation2d aimPoint,
      Rotation2d robotFaceOffset,
      Rotation2d fallbackHeading) {
    double dx = aimPoint.getX() - shooterLocation.getX();
    double dy = aimPoint.getY() - shooterLocation.getY();
    if (dx * dx + dy * dy < kMinRateRangeSqMeters) {
      return fallbackHeading;
    }
    return Rotation2d.fromRadians(Math.atan2(dy, dx)).plus(robotFaceOffset);
  }

  /**
   * Computes the first-order rate of change of the field bearing from {@code shooterLocation} to
   * {@code aimPoint} (rad/s, CCW positive), clamping the range denominator to at least {@code
   * minRangeMeters}.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity field-relative shooter velocity
   * @param aimPoint field-relative aim point, in meters
   * @param minRangeMeters minimum effective range denominator floor, in meters
   * @return field bearing angular velocity, in rad/s
   */
  public static double fieldAimRate(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      Translation2d aimPoint,
      double minRangeMeters) {
    double dx = aimPoint.getX() - shooterLocation.getX();
    double dy = aimPoint.getY() - shooterLocation.getY();
    double r2 = dx * dx + dy * dy;
    if (r2 < kMinRateRangeSqMeters) {
      return 0.0;
    }
    double effR2 = Math.max(minRangeMeters * minRangeMeters, r2);
    return (dy * shooterVelocity.vxMetersPerSecond - dx * shooterVelocity.vyMetersPerSecond)
        / effR2;
  }

  /**
   * Computes the robot-relative angular velocity required for a turret to track {@code aimPoint}
   * while the chassis translates and spins ({@code fieldAimRate - chassisOmega}), in rad/s.
   *
   * @param shooterLocation field-relative turret pivot location, in meters
   * @param shooterVelocity field-relative turret pivot velocity (including chassis {@code omega})
   * @param aimPoint field-relative aim point, in meters
   * @param minRangeMeters minimum effective range denominator floor, in meters
   * @return turret robot-relative angular velocity feedforward, in rad/s
   */
  public static double turretAimRate(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      Translation2d aimPoint,
      double minRangeMeters) {
    return fieldAimRate(shooterLocation, shooterVelocity, aimPoint, minRangeMeters)
        - shooterVelocity.omegaRadiansPerSecond;
  }

  /**
   * Computes the second-order angular acceleration of the field bearing from {@code
   * shooterLocation} to {@code aimPoint} (rad/s^2, CCW positive), combining Coriolis and linear
   * acceleration terms with a range denominator floor {@code minRangeMeters}.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity field-relative shooter velocity
   * @param fieldRelativeAccel field-relative linear acceleration (nullable for Coriolis-only)
   * @param aimPoint field-relative aim point, in meters
   * @param minRangeMeters minimum effective range denominator floor, in meters
   * @return field bearing angular acceleration, in rad/s^2
   */
  public static double fieldAimAccel(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      ChassisAccels fieldRelativeAccel,
      Translation2d aimPoint,
      double minRangeMeters) {
    double dx = aimPoint.getX() - shooterLocation.getX();
    double dy = aimPoint.getY() - shooterLocation.getY();
    double r2 = dx * dx + dy * dy;
    if (r2 < kMinAccelRangeSqMeters) {
      return 0.0;
    }
    double effR2 = Math.max(minRangeMeters * minRangeMeters, r2);
    double vx = shooterVelocity.vxMetersPerSecond;
    double vy = shooterVelocity.vyMetersPerSecond;
    double omegaFf = (dy * vx - dx * vy) / effR2;
    double coriolis = 2.0 * omegaFf * (dx * vx + dy * vy) / effR2;
    double linTerm = 0.0;
    if (fieldRelativeAccel != null) {
      double ax = fieldRelativeAccel.axMetersPerSecondSquared;
      double ay = fieldRelativeAccel.ayMetersPerSecondSquared;
      if (Double.isFinite(ax) && Double.isFinite(ay)) {
        linTerm = (dy * ax - dx * ay) / effR2;
      }
    }
    return coriolis + linTerm;
  }
}
