// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Pure-Java 3D gravity subtraction and {@link MountPoseConfigs} rotation helpers for {@link
 * OverPigeon}.
 */
public final class PigeonMath {
  /** Standard gravity in meters per second squared ({@code 9.80665 m/s^2}). */
  public static final double kStandardGravityMetersPerSecondSquared = 9.80665;

  private PigeonMath() {}

  /**
   * Builds the {@link Rotation3d} mapping vectors from Pigeon 2 case axes into the robot coordinate
   * frame (+X forward, +Y left, +Z up).
   *
   * @param mountPose Pigeon 2 mount pose configuration
   * @return Pigeon-to-robot rotation
   */
  public static Rotation3d mountPoseToRobotRotation(MountPoseConfigs mountPose) {
    Objects.requireNonNull(mountPose, "mountPose");
    return new Rotation3d(
        Units.degreesToRadians(mountPose.MountPoseRoll),
        Units.degreesToRadians(-mountPose.MountPosePitch),
        Units.degreesToRadians(-mountPose.MountPoseYaw));
  }

  /**
   * Converts raw acceleration and gravity-vector components (in {@code g}) into linear acceleration
   * in {@code m/s^2}.
   *
   * @param accelerationGs raw acceleration component in {@code g}
   * @param gravityVectorGs gravity-vector component in {@code g}
   * @return gravity-compensated linear acceleration in {@code m/s^2}
   */
  public static double subtractGravityMetersPerSecondSquared(
      double accelerationGs, double gravityVectorGs) {
    return (accelerationGs - gravityVectorGs) * kStandardGravityMetersPerSecondSquared;
  }

  /**
   * Subtracts 3D gravity (in {@code g}) and rotates the linear acceleration into the robot frame
   * (+X forward, +Y left, +Z up) in {@code m/s^2}.
   *
   * @param accelXGs raw Pigeon X acceleration in {@code g}
   * @param accelYGs raw Pigeon Y acceleration in {@code g}
   * @param accelZGs raw Pigeon Z acceleration in {@code g}
   * @param gravityXGs Pigeon X gravity-vector component in {@code g}
   * @param gravityYGs Pigeon Y gravity-vector component in {@code g}
   * @param gravityZGs Pigeon Z gravity-vector component in {@code g}
   * @param mountPose Pigeon mount pose configuration
   * @return robot-frame linear acceleration in {@code m/s^2}
   */
  public static Translation3d toRobotLinearAccelerationMetersPerSecondSquared(
      double accelXGs,
      double accelYGs,
      double accelZGs,
      double gravityXGs,
      double gravityYGs,
      double gravityZGs,
      MountPoseConfigs mountPose) {
    Translation3d pigeonLinear =
        new Translation3d(
            subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs),
            subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs),
            subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs));
    return pigeonLinear.rotateBy(mountPoseToRobotRotation(mountPose));
  }
}
