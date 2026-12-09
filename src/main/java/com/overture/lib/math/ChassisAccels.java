// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/** Chassis accelerations, the derivative counterpart of {@link ChassisSpeeds}. */
public class ChassisAccels {
  /** Acceleration along the x axis, in meters per second squared. */
  public double axMetersPerSecondSquared;

  /** Acceleration along the y axis, in meters per second squared. */
  public double ayMetersPerSecondSquared;

  /** Angular acceleration, in radians per second squared. */
  public double omegaRadiansPerSecondSquared;

  /** Linear accelerations are clamped to this magnitude to reject differentiation spikes. */
  private static final double kMaxLinearAccel = 25.0;

  /** Angular accelerations are clamped to this magnitude to reject differentiation spikes. */
  private static final double kMaxAngularAccel = 60.0;

  /**
   * Constructs a {@code ChassisAccels} with zero linear and angular acceleration. Use this as a
   * safe default or placeholder when acceleration compensation is not available yet.
   */
  public ChassisAccels() {
    this(0.0, 0.0, 0.0);
  }

  /**
   * Constructs a {@code ChassisAccels} from explicit linear and angular acceleration components.
   * Use this when building an acceleration sample from an IMU reading or unit test fixture.
   *
   * @param ax acceleration along the x axis, in meters per second squared
   * @param ay acceleration along the y axis, in meters per second squared
   * @param omega angular acceleration, in radians per second squared
   */
  public ChassisAccels(double ax, double ay, double omega) {
    this.axMetersPerSecondSquared = ax;
    this.ayMetersPerSecondSquared = ay;
    this.omegaRadiansPerSecondSquared = omega;
  }

  /**
   * Constructs a {@code ChassisAccels} by differentiating two consecutive speed samples over the
   * default 20 ms period, clamping spikes to reject differentiation noise. Use this in standard 50
   * Hz robot loops when you want chassis acceleration from velocity readings.
   *
   * @param currentSpeed the current chassis speeds
   * @param lastSpeed the chassis speeds from the previous loop
   */
  public ChassisAccels(ChassisSpeeds currentSpeed, ChassisSpeeds lastSpeed) {
    this(currentSpeed, lastSpeed, 0.02);
  }

  /**
   * Constructs a {@code ChassisAccels} by differentiating two speed samples over a measured period,
   * clamping spikes to reject differentiation noise. Use this when the actual loop period {@code
   * periodSeconds} is measured rather than fixed at 20 ms.
   *
   * @param currentSpeed the current chassis speeds
   * @param lastSpeed the chassis speeds from the previous sample
   * @param periodSeconds the time elapsed between the two samples, in seconds
   */
  public ChassisAccels(ChassisSpeeds currentSpeed, ChassisSpeeds lastSpeed, double periodSeconds) {
    axMetersPerSecondSquared =
        clamp(
            (currentSpeed.vxMetersPerSecond - lastSpeed.vxMetersPerSecond) / periodSeconds,
            kMaxLinearAccel);
    ayMetersPerSecondSquared =
        clamp(
            (currentSpeed.vyMetersPerSecond - lastSpeed.vyMetersPerSecond) / periodSeconds,
            kMaxLinearAccel);
    omegaRadiansPerSecondSquared =
        clamp(
            (currentSpeed.omegaRadiansPerSecond - lastSpeed.omegaRadiansPerSecond) / periodSeconds,
            kMaxAngularAccel);
  }

  /** Symmetrically clamps {@code accel} to {@code [-limit, +limit]}. */
  private static double clamp(double accel, double limit) {
    if (Math.abs(accel) > limit) {
      return Math.copySign(limit, accel);
    }
    return accel;
  }

  /**
   * Converts robot-relative accelerations into field-relative accelerations using {@code
   * robotAngle}. Use this when feeding robot-frame accelerations into field-frame calculations such
   * as {@link TargetingWhileMoving}.
   *
   * @param ax acceleration along the robot's x axis, in meters per second squared
   * @param ay acceleration along the robot's y axis, in meters per second squared
   * @param omega angular acceleration, in radians per second squared
   * @param robotAngle the robot's field-relative heading
   * @return the field-relative accelerations
   */
  public static ChassisAccels fromRobotRelativeAccels(
      double ax, double ay, double omega, Rotation2d robotAngle) {
    // CCW rotation out of chassis frame
    Translation2d rotated = new Translation2d(ax, ay).rotateBy(robotAngle);
    return new ChassisAccels(rotated.getX(), rotated.getY(), omega);
  }

  /**
   * Converts a robot-relative {@code ChassisAccels} into field-relative accelerations using {@code
   * robotAngle}. Use this right after {@code chassis.getCurrentAccels()} before calling {@link
   * TargetingWhileMoving#getMovingTarget}.
   *
   * @param robotRelativeAccels the robot-relative accelerations
   * @param robotAngle the robot's field-relative heading
   * @return the field-relative accelerations
   */
  public static ChassisAccels fromRobotRelativeAccels(
      ChassisAccels robotRelativeAccels, Rotation2d robotAngle) {
    return fromRobotRelativeAccels(
        robotRelativeAccels.axMetersPerSecondSquared,
        robotRelativeAccels.ayMetersPerSecondSquared,
        robotRelativeAccels.omegaRadiansPerSecondSquared,
        robotAngle);
  }
}
