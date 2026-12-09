// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.TargetingWhileMoving;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private pure target-bearing and aim-feedforward geometry helpers for {@link
 * SwerveChassis}.
 */
final class AimMath {
  /**
   * Resolved field-relative aiming setpoint and first/second-order bearing feedforwards.
   *
   * @param valid {@code false} when target coincides with robot position
   * @param targetHeading desired field-relative robot heading
   * @param omegaFfRadPerSec bearing angular-rate feedforward, in rad/s
   * @param alphaFfRadPerSec2 bearing angular-acceleration feedforward, in rad/s^2
   */
  record AimTarget(
      boolean valid, Rotation2d targetHeading, double omegaFfRadPerSec, double alphaFfRadPerSec2) {
    static final AimTarget INVALID = new AimTarget(false, Rotation2d.kZero, 0.0, 0.0);
  }

  /** Utility class; not instantiable. */
  private AimMath() {}

  /**
   * Computes desired field heading and bearing-rate / bearing-acceleration feedforwards to aim a
   * chosen robot face at {@code fieldTargetMeters}.
   *
   * @param robotPose current robot field pose (meters, radians)
   * @param measuredRobotSpeeds measured robot-relative chassis velocities (m/s, rad/s)
   * @param fieldTargetMeters target field coordinates, in meters
   * @param robotFaceOffset heading offset for the aiming face ({@code ZERO} = front, {@code PI} =
   *     back)
   * @param minSpeedForFfMps linear speed floor below which bearing feedforward is zeroed, in m/s
   * @param rangeFloorMeters minimum effective distance floor to avoid near-zero singularities, in
   *     meters
   * @return resolved {@link AimTarget}
   */
  static AimTarget computeAimPoint(
      Pose2d robotPose,
      ChassisSpeeds measuredRobotSpeeds,
      Translation2d fieldTargetMeters,
      Rotation2d robotFaceOffset,
      double minSpeedForFfMps,
      double rangeFloorMeters) {
    Rotation2d heading = robotPose.getRotation();
    Translation2d pos = robotPose.getTranslation();
    Translation2d delta = fieldTargetMeters.minus(pos);
    if (delta.getX() * delta.getX() + delta.getY() * delta.getY() < 1e-6) {
      return AimTarget.INVALID;
    }
    Rotation2d targetHeading =
        (delta.getNorm() > 1e-6 ? delta.getAngle() : Rotation2d.kZero).plus(robotFaceOffset);
    ChassisSpeeds fieldVel = ChassisSpeeds.fromRobotRelativeSpeeds(measuredRobotSpeeds, heading);
    if (Math.hypot(fieldVel.vxMetersPerSecond, fieldVel.vyMetersPerSecond) < minSpeedForFfMps) {
      return new AimTarget(true, targetHeading, 0.0, 0.0);
    }
    double omegaFf =
        TargetingWhileMoving.getFieldAimRate(pos, fieldVel, fieldTargetMeters, rangeFloorMeters);
    double alphaFf =
        TargetingWhileMoving.getFieldAimAccel(
            pos, fieldVel, null, fieldTargetMeters, rangeFloorMeters);
    return new AimTarget(true, targetHeading, omegaFf, alphaFf);
  }
}
