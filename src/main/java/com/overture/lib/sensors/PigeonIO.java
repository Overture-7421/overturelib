// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;

/**
 * Package-private hardware seam between {@link OverPigeon} and a physical CTRE {@code Pigeon2}.
 *
 * <p>Satisfied by {@link PhoenixPigeonIO} on robots and by an in-memory adapter in JUnit tests,
 * letting tests exercise {@link OverPigeon}'s mount-pose caching, gravity subtraction, simulation
 * channel handling, and heading helpers without Phoenix native libraries.
 */
interface PigeonIO {
  /**
   * Reusable snapshot of raw Pigeon 2 case-frame acceleration and gravity signals (in {@code g}).
   */
  final class AccelSample {
    double accelXGs;
    double accelYGs;
    double accelZGs;
    double gravityXGs;
    double gravityYGs;
    double gravityZGs;
  }

  /** Reusable snapshot of chassis-frame proper acceleration (in {@code m/s^2}) and tilt (deg). */
  final class SimAccelSample {
    double properAccelXMps2;
    double properAccelYMps2;
    double properAccelZMps2;
    double rollDeg;
    double pitchDeg;
  }

  /**
   * Returns {@code true} when a simulated companion accelerometer channel is active.
   *
   * @return {@code true} if reading from the simulation accelerometer channel
   */
  boolean hasSimAccelChannel();

  /** Refreshes the accelerometer or simulation tilt signals from CAN. */
  void refreshLinearAccelSignals();

  /**
   * Populates {@code out} from the cached companion simulation accelerometer and tilt signals.
   *
   * @param out reusable destination sample
   */
  void readCachedSimAccel(SimAccelSample out);

  /**
   * Populates {@code out} from the cached hardware accelerometer and gravity signals.
   *
   * @param out reusable destination sample
   */
  void readCachedLinearAccelSignals(AccelSample out);

  /**
   * Returns latency-compensated yaw (degrees) from the most recent batched odometry refresh.
   *
   * @return latency-compensated yaw in degrees
   */
  double getLatencyCompensatedYawDegrees();

  /**
   * Returns cached world-Z angular velocity (deg/s) from the most recent batched refresh.
   *
   * @return cached yaw rate in degrees per second
   */
  double getCachedAngularVelocityZDegreesPerSecond();

  /**
   * Refreshes and returns world-Z angular velocity in degrees per second.
   *
   * @return refreshed yaw rate in degrees per second
   */
  double refreshAngularVelocityZDegreesPerSecond();

  /**
   * Refreshes and returns current yaw angle in degrees.
   *
   * @return refreshed yaw angle in degrees
   */
  double getYawDegrees();

  /**
   * Refreshes and returns current pitch angle in degrees.
   *
   * @return refreshed pitch angle in degrees
   */
  double getPitchDegrees();

  /**
   * Returns cached pitch angle in degrees from the most recent batched refresh.
   *
   * @return cached pitch angle in degrees
   */
  default double getCachedPitchDegrees() {
    return 0.0;
  }

  /**
   * Returns cached roll angle in degrees from the most recent batched refresh.
   *
   * @return cached roll angle in degrees
   */
  default double getCachedRollDegrees() {
    return 0.0;
  }

  /**
   * Refreshes and returns current roll angle in degrees.
   *
   * @return refreshed roll angle in degrees
   */
  double getRollDegrees();

  /**
   * Sets the Pigeon's current yaw angle in degrees.
   *
   * @param yawDegrees new yaw angle in degrees
   */
  void setYawDegrees(double yawDegrees);

  /**
   * Returns {@code true} when the Pigeon is currently responding on CAN.
   *
   * @return connection flag
   */
  boolean isConnected();

  /**
   * Applies a full {@link Pigeon2Configuration} to hardware.
   *
   * @param config Phoenix 6 configuration to apply
   * @return {@code true} if the device returned status OK
   */
  boolean applyConfig(Pigeon2Configuration config);

  /**
   * Reads stored {@link MountPoseConfigs} from the device into {@code out}.
   *
   * @param out destination mount pose config populated on success
   * @return {@code true} if the read succeeded
   */
  boolean readMountPose(MountPoseConfigs out);

  /**
   * Returns the 200 Hz yaw and world-Z angular velocity signals for batched refresh.
   *
   * @return odometry status signals
   */
  BaseStatusSignal[] getOdometrySignals();

  /**
   * Returns all chassis-relevant signals (yaw, yaw-rate, and accel/tilt) for one batched pass.
   *
   * @return chassis status signals
   */
  BaseStatusSignal[] getChassisSignals();

  /**
   * Returns the CAN bus this Pigeon lives on.
   *
   * @return CAN bus handle
   */
  CANBus getCanBus();
}
