// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Chassis accelerations, the derivative counterpart of {@link ChassisVelocities}. */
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

  /** Constructs a ChassisAccels with zero acceleration. */
  public ChassisAccels() {
    this(0.0, 0.0, 0.0);
  }

  /**
   * Constructs a ChassisAccels from its components.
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
   * Constructs a ChassisAccels by differentiating two speed samples over the default 20 ms period.
   *
   * @param currentSpeed the current chassis speeds
   * @param lastSpeed the chassis speeds from the previous sample
   */
  public ChassisAccels(ChassisVelocities currentSpeed, ChassisVelocities lastSpeed) {
    this(currentSpeed, lastSpeed, 0.02);
  }

  /**
   * Constructs a ChassisAccels by differentiating two speed samples.
   *
   * @param currentSpeed the current chassis speeds
   * @param lastSpeed the chassis speeds from the previous sample
   * @param periodSeconds the time between the two samples, in seconds
   */
  public ChassisAccels(
      ChassisVelocities currentSpeed, ChassisVelocities lastSpeed, double periodSeconds) {
    axMetersPerSecondSquared =
        clamp((currentSpeed.vx - lastSpeed.vx) / periodSeconds, kMaxLinearAccel);
    ayMetersPerSecondSquared =
        clamp((currentSpeed.vy - lastSpeed.vy) / periodSeconds, kMaxLinearAccel);
    omegaRadiansPerSecondSquared =
        clamp((currentSpeed.omega - lastSpeed.omega) / periodSeconds, kMaxAngularAccel);
  }

  private static double clamp(double accel, double limit) {
    if (Math.abs(accel) > limit) {
      return Math.copySign(limit, accel);
    }
    return accel;
  }

  /**
   * Converts robot relative accelerations into field relative accelerations.
   *
   * @param ax acceleration along the robot's x axis, in meters per second squared
   * @param ay acceleration along the robot's y axis, in meters per second squared
   * @param omega angular acceleration, in radians per second squared
   * @param robotAngle the robot's field relative angle
   * @return the field relative accelerations
   */
  public static ChassisAccels fromRobotRelativeAccels(
      double ax, double ay, double omega, Rotation2d robotAngle) {
    // CCW rotation out of chassis frame
    Translation2d rotated = new Translation2d(ax, ay).rotateBy(robotAngle);
    return new ChassisAccels(rotated.getX(), rotated.getY(), omega);
  }

  /**
   * Converts robot relative accelerations into field relative accelerations.
   *
   * @param robotRelativeAccels the robot relative accelerations
   * @param robotAngle the robot's field relative angle
   * @return the field relative accelerations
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
