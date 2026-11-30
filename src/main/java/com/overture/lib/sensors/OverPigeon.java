// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.util.Alert;

/**
 * A Pigeon 2 that raises a driver station alert when it stops responding and provides
 * gravity-compensated robot-frame linear acceleration.
 *
 * <p>Configure {@code MountPose} on the Pigeon 2 whenever the sensor is not mounted flat with +X
 * forward and +Z up, so its reported yaw, angular velocity, acceleration, and gravity vector are
 * aligned with the robot's coordinate frame.
 */
public class OverPigeon extends Pigeon2 {
  /** Standard gravity in meters per second squared, used to convert Pigeon {@code g} signals. */
  public static final double kStandardGravityMetersPerSecondSquared = 9.80665;

  private static final double kDefaultMotionSignalHz = 100.0;

  private final Alert isConnectedAlert =
      new Alert("Devices", "Pigeon is not connected", Alert.Level.MEDIUM);

  private final StatusSignal<LinearAcceleration> accelerationXSignal;
  private final StatusSignal<LinearAcceleration> accelerationYSignal;
  private final StatusSignal<Double> gravityVectorXSignal;
  private final StatusSignal<Double> gravityVectorYSignal;
  private final StatusSignal<AngularVelocity> angularVelocityZWorldSignal;

  /**
   * Constructs an OverPigeon on the default CAN bus.
   *
   * @param deviceId the CAN id of the Pigeon
   */
  public OverPigeon(int deviceId) {
    this(deviceId, new CANBus(""));
  }

  /**
   * Constructs an OverPigeon.
   *
   * @param deviceId the CAN id of the Pigeon
   * @param canbus the CAN bus the Pigeon lives on
   */
  public OverPigeon(int deviceId, CANBus canbus) {
    super(deviceId, canbus);

    isConnectedAlert.setText("Pigeon " + deviceId + " is not connected");

    accelerationXSignal = getAccelerationX(false);
    accelerationYSignal = getAccelerationY(false);
    gravityVectorXSignal = getGravityVectorX(false);
    gravityVectorYSignal = getGravityVectorY(false);
    angularVelocityZWorldSignal = getAngularVelocityZWorld(false);

    // On CAN 2.0 these default to 10 Hz, which is too slow to catch wheel slip or collisions.
    BaseStatusSignal.setUpdateFrequencyForAll(
        kDefaultMotionSignalHz,
        accelerationXSignal,
        accelerationYSignal,
        gravityVectorXSignal,
        gravityVectorYSignal,
        angularVelocityZWorldSignal);
  }

  /** Raises the disconnection alert when the device stops responding. */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }

  /**
   * Converts a raw Pigeon acceleration reading and matching gravity-vector component (both in
   * {@code g}) into gravity-compensated linear acceleration in meters per second squared.
   *
   * @param accelerationGs raw Pigeon acceleration component, in {@code g}
   * @param gravityVectorGs Pigeon gravity-vector component along the same axis, in {@code g}
   * @return gravity-compensated linear acceleration, in meters per second squared
   */
  public static double subtractGravityMetersPerSecondSquared(
      double accelerationGs, double gravityVectorGs) {
    return (accelerationGs - gravityVectorGs) * kStandardGravityMetersPerSecondSquared;
  }

  /**
   * Refreshes and returns the gravity-compensated forward (+X) linear acceleration in the robot
   * frame, in meters per second squared.
   *
   * @return forward linear acceleration, in meters per second squared
   */
  public double getLinearAccelerationXMetersPerSecondSquared() {
    BaseStatusSignal.refreshAll(accelerationXSignal, gravityVectorXSignal);
    return subtractGravityMetersPerSecondSquared(
        accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble());
  }

  /**
   * Refreshes and returns the gravity-compensated leftward (+Y) linear acceleration in the robot
   * frame, in meters per second squared.
   *
   * @return leftward linear acceleration, in meters per second squared
   */
  public double getLinearAccelerationYMetersPerSecondSquared() {
    BaseStatusSignal.refreshAll(accelerationYSignal, gravityVectorYSignal);
    return subtractGravityMetersPerSecondSquared(
        accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble());
  }

  /**
   * Refreshes all four accelerometer/gravity signals in one batch and returns the
   * gravity-compensated planar linear acceleration in the robot frame, in meters per second
   * squared.
   *
   * @return robot-frame linear acceleration {@code (ax, ay)}, in meters per second squared
   */
  public Translation2d getLinearAccelerationMetersPerSecondSquared() {
    BaseStatusSignal.refreshAll(
        accelerationXSignal, accelerationYSignal, gravityVectorXSignal, gravityVectorYSignal);
    return new Translation2d(
        subtractGravityMetersPerSecondSquared(
            accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble()),
        subtractGravityMetersPerSecondSquared(
            accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble()));
  }

  /**
   * Refreshes and returns the mount-calibrated yaw angular velocity about the world Z axis, in
   * radians per second.
   *
   * @return yaw angular velocity, in radians per second
   */
  public double getAngularVelocityZRadiansPerSecond() {
    return Units.degreesToRadians(angularVelocityZWorldSignal.refresh().getValueAsDouble());
  }
}
