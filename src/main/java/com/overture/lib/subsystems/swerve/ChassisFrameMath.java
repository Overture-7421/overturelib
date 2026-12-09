// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private pure kinematics and rigid-body frame-transform helpers for {@link SwerveChassis}.
 */
final class ChassisFrameMath {
  /** Utility class; not instantiable. */
  private ChassisFrameMath() {}

  /**
   * Returns the field-frame pose of a robot-mounted point given the chassis center pose.
   *
   * @param robotPose current robot center pose on the field (meters, radians)
   * @param pointInRobotMeters offset from robot center (+X forward, +Y left), in meters
   * @return field pose of that robot-mounted point
   */
  static Pose2d fieldPoseOf(Pose2d robotPose, Translation2d pointInRobotMeters) {
    return new Pose2d(
        robotPose.getTranslation().plus(pointInRobotMeters.rotateBy(robotPose.getRotation())),
        robotPose.getRotation());
  }

  /**
   * Converts velocities specified at an off-center pivot point into equivalent chassis-center
   * velocities.
   *
   * @param pointSpeeds desired velocities at {@code centerOfRotationMeters} (m/s, rad/s)
   * @param centerOfRotationMeters pivot offset in robot frame (+X forward, +Y left), in meters
   * @return equivalent velocities at chassis center (m/s, rad/s)
   */
  static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d centerOfRotationMeters) {
    double px = centerOfRotationMeters.getX();
    double py = centerOfRotationMeters.getY();
    return new ChassisSpeeds(
        pointSpeeds.vxMetersPerSecond + pointSpeeds.omegaRadiansPerSecond * py,
        pointSpeeds.vyMetersPerSecond - pointSpeeds.omegaRadiansPerSecond * px,
        pointSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Converts chassis-center velocities into the velocity of an off-center robot-mounted point.
   *
   * @param centerSpeeds velocities at chassis center (m/s, rad/s)
   * @param pointInRobotMeters point offset in robot frame (+X forward, +Y left), in meters
   * @return equivalent velocities at {@code pointInRobotMeters} (m/s, rad/s)
   */
  static ChassisSpeeds toPointSpeeds(ChassisSpeeds centerSpeeds, Translation2d pointInRobotMeters) {
    double px = pointInRobotMeters.getX();
    double py = pointInRobotMeters.getY();
    return new ChassisSpeeds(
        centerSpeeds.vxMetersPerSecond - centerSpeeds.omegaRadiansPerSecond * py,
        centerSpeeds.vyMetersPerSecond + centerSpeeds.omegaRadiansPerSecond * px,
        centerSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Converts field-relative speeds to robot-relative speeds with angular phase-lead compensation to
   * cancel spin skew during combined translation and rotation.
   *
   * @param fieldSpeeds desired field-relative velocities (m/s, rad/s)
   * @param heading current estimated field heading
   * @param measuredOmegaRadPerSec measured yaw angular velocity, in rad/s
   * @param leadSeconds phase-lead compensation horizon, in seconds
   * @return skew-compensated robot-relative velocities
   */
  static ChassisSpeeds fieldToRobotRelative(
      ChassisSpeeds fieldSpeeds,
      Rotation2d heading,
      double measuredOmegaRadPerSec,
      double leadSeconds) {
    Rotation2d compensatedHeading =
        heading.plus(Rotation2d.fromRadians(measuredOmegaRadPerSec * leadSeconds));
    return ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, compensatedHeading);
  }
}
