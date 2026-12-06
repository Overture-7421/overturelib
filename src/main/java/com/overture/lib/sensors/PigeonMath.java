// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Pure-Java 3D gravity subtraction and precomputed {@link MountPoseConfigs} rotation transform
 * shared directly by {@link OverPigeon} and in-process tests.
 */
public final class PigeonMath {
  /** Standard gravity in meters per second squared ({@code 9.80665 m/s^2}). */
  public static final double kStandardGravityMetersPerSecondSquared = 9.80665;

  private PigeonMath() {}

  /**
   * Immutable 3x3 rotation matrix mapping Pigeon 2 case-axis linear acceleration into the robot
   * coordinate frame (+X forward, +Y left, +Z up) without per-loop matrix reconstruction.
   */
  public static final class MountPoseTransform {
    public static final MountPoseTransform IDENTITY =
        new MountPoseTransform(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);

    private final double r00, r01, r02;
    private final double r10, r11, r12;
    private final double r20, r21, r22;

    private MountPoseTransform(
        double r00,
        double r01,
        double r02,
        double r10,
        double r11,
        double r12,
        double r20,
        double r21,
        double r22) {
      this.r00 = r00;
      this.r01 = r01;
      this.r02 = r02;
      this.r10 = r10;
      this.r11 = r11;
      this.r12 = r12;
      this.r20 = r20;
      this.r21 = r21;
      this.r22 = r22;
    }

    /** Precomputes the Pigeon-to-robot 3x3 rotation matrix for {@code mountPose}. */
    public static MountPoseTransform fromMountPose(MountPoseConfigs mountPose) {
      Rotation3d rot = mountPoseToRobotRotation(Objects.requireNonNull(mountPose, "mountPose"));
      Translation3d ex = new Translation3d(1.0, 0.0, 0.0).rotateBy(rot);
      Translation3d ey = new Translation3d(0.0, 1.0, 0.0).rotateBy(rot);
      Translation3d ez = new Translation3d(0.0, 0.0, 1.0).rotateBy(rot);
      return new MountPoseTransform(
          ex.getX(), ey.getX(), ez.getX(),
          ex.getY(), ey.getY(), ez.getY(),
          ex.getZ(), ey.getZ(), ez.getZ());
    }

    /** Subtracts gravity (in g) and returns robot-frame +X linear acceleration (m/s^2). */
    public double toRobotX(
        double accelXGs,
        double accelYGs,
        double accelZGs,
        double gravityXGs,
        double gravityYGs,
        double gravityZGs) {
      double lx = subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs);
      double ly = subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs);
      double lz = subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs);
      return r00 * lx + r01 * ly + r02 * lz;
    }

    /** Subtracts gravity (in g) and returns robot-frame +Y linear acceleration (m/s^2). */
    public double toRobotY(
        double accelXGs,
        double accelYGs,
        double accelZGs,
        double gravityXGs,
        double gravityYGs,
        double gravityZGs) {
      double lx = subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs);
      double ly = subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs);
      double lz = subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs);
      return r10 * lx + r11 * ly + r12 * lz;
    }

    /** Subtracts gravity (in g) and returns robot-frame planar linear acceleration (m/s^2). */
    public Translation2d toRobot2d(
        double accelXGs,
        double accelYGs,
        double accelZGs,
        double gravityXGs,
        double gravityYGs,
        double gravityZGs) {
      double lx = subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs);
      double ly = subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs);
      double lz = subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs);
      return new Translation2d(
          r00 * lx + r01 * ly + r02 * lz, r10 * lx + r11 * ly + r12 * lz);
    }

    /** Subtracts gravity (in g) and returns robot-frame 3D linear acceleration (m/s^2). */
    public Translation3d toRobot3d(
        double accelXGs,
        double accelYGs,
        double accelZGs,
        double gravityXGs,
        double gravityYGs,
        double gravityZGs) {
      double lx = subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs);
      double ly = subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs);
      double lz = subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs);
      return new Translation3d(
          r00 * lx + r01 * ly + r02 * lz,
          r10 * lx + r11 * ly + r12 * lz,
          r20 * lx + r21 * ly + r22 * lz);
    }
  }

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
   * (+X forward, +Y left, +Z up) in {@code m/s^2} using the same {@link MountPoseTransform} 3x3
   * rotation path executed by {@link OverPigeon} at runtime.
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
    return MountPoseTransform.fromMountPose(mountPose)
        .toRobot3d(accelXGs, accelYGs, accelZGs, gravityXGs, gravityYGs, gravityZGs);
  }

  /**
   * Returns the HAL {@link edu.wpi.first.hal.SimDevice} name used in simulation to receive
   * chassis-frame proper acceleration ({@code accelX}, {@code accelY}, {@code accelZ} in {@code
   * m/s^2}) on the same mapped {@code phoenix6/pigeon2} device.
   *
   * @param deviceId CAN id of the Pigeon 2
   * @return companion HAL SimDevice name
   */
  public static String simAccelDeviceName(int deviceId) {
    return "CANGyro:Pigeon 2 (v6)[" + deviceId + "]/Accel";
  }

  /**
   * Subtracts 3D gravity from chassis-frame proper acceleration (in {@code m/s^2}) using robot roll
   * and pitch (in radians). Returns {@code (NaN, NaN, NaN)} if the proper-acceleration magnitude is
   * below {@code 1 m/s^2} (indicating an unpopulated simulator channel).
   *
   * @param axMps2 chassis-frame proper X acceleration in {@code m/s^2}
   * @param ayMps2 chassis-frame proper Y acceleration in {@code m/s^2}
   * @param azMps2 chassis-frame proper Z acceleration in {@code m/s^2}
   * @param rollRad robot roll angle in radians
   * @param pitchRad robot pitch angle in radians
   * @return gravity-compensated chassis-frame linear acceleration in {@code m/s^2}
   */
  public static Translation3d subtractChassisGravity(
      double axMps2, double ayMps2, double azMps2, double rollRad, double pitchRad) {
    double normSq = axMps2 * axMps2 + ayMps2 * ayMps2 + azMps2 * azMps2;
    if (!Double.isFinite(normSq) || normSq < 1.0) {
      return new Translation3d(Double.NaN, Double.NaN, Double.NaN);
    }
    double g = kStandardGravityMetersPerSecondSquared;
    double gx = -g * Math.sin(pitchRad);
    double gy = g * Math.cos(pitchRad) * Math.sin(rollRad);
    double gz = g * Math.cos(pitchRad) * Math.cos(rollRad);
    return new Translation3d(axMps2 - gx, ayMps2 - gy, azMps2 - gz);
  }
}
