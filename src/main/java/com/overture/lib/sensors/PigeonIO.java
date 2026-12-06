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

  /** Returns {@code true} when a simulated companion accelerometer channel is active. */
  boolean hasSimAccelChannel();

  /** Refreshes the accelerometer or simulation tilt signals from CAN. */
  void refreshLinearAccelSignals();

  /** Populates {@code out} from the cached companion simulation accelerometer and tilt signals. */
  void readCachedSimAccel(SimAccelSample out);

  /** Populates {@code out} from the cached hardware accelerometer and gravity signals. */
  void readCachedLinearAccelSignals(AccelSample out);

  /** Returns latency-compensated yaw (degrees) from the most recent batched odometry refresh. */
  double getLatencyCompensatedYawDegrees();

  /** Returns cached world-Z angular velocity (deg/s) from the most recent batched refresh. */
  double getCachedAngularVelocityZDegreesPerSecond();

  /** Refreshes and returns world-Z angular velocity in degrees per second. */
  double refreshAngularVelocityZDegreesPerSecond();

  /** Refreshes and returns current yaw angle in degrees. */
  double getYawDegrees();

  /** Refreshes and returns current pitch angle in degrees. */
  double getPitchDegrees();

  /** Refreshes and returns current roll angle in degrees. */
  double getRollDegrees();

  /** Sets the Pigeon's current yaw angle in degrees. */
  void setYawDegrees(double yawDegrees);

  /** Returns {@code true} when the Pigeon is currently responding on CAN. */
  boolean isConnected();

  /** Applies a full {@link Pigeon2Configuration} to hardware and returns {@code true} on OK. */
  boolean applyConfig(Pigeon2Configuration config);

  /** Reads stored {@link MountPoseConfigs} from the device into {@code out}; returns OK flag. */
  boolean readMountPose(MountPoseConfigs out);

  /** Returns the 200 Hz yaw and world-Z angular velocity signals for batched refresh. */
  BaseStatusSignal[] getOdometrySignals();

  /** Returns all chassis-relevant signals (yaw, yaw-rate, and accel/tilt) for one batched pass. */
  BaseStatusSignal[] getChassisSignals();

  /** Returns the CAN bus this Pigeon lives on. */
  CANBus getCanBus();
}
