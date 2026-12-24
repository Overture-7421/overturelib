// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Immutable timestamped odometry snapshot captured by {@link OdometrySampler} at high rate (250 Hz)
 * for chronological replay into {@link com.overture.lib.math.SlipAwarePoseEstimator} and 100 Hz
 * inner-loop feedback.
 *
 * @param timestampSeconds sample timestamp on the chassis FPGA/monotonic clock, in seconds
 * @param yaw latency-compensated robot heading from the IMU
 * @param modulePositions 4-element array of wheel positions (FL, FR, BL, BR)
 * @param accelXMps2 gravity-compensated robot-frame +X linear acceleration, in m/s^2 (or NaN)
 * @param accelYMps2 gravity-compensated robot-frame +Y linear acceleration, in m/s^2 (or NaN)
 * @param pitchDegrees chassis pitch angle from the IMU, in degrees
 * @param rollDegrees chassis roll angle from the IMU, in degrees
 * @param moduleStates optional 4-element array of coupling-compensated wheel velocities (nullable)
 * @param gyroOmegaRadPerSec yaw angular velocity from the IMU, in rad/s (or NaN)
 * @param turnVelocitiesRps optional 4-element array of measured steer velocities in RPS (nullable)
 */
record OdometrySample(
    double timestampSeconds,
    Rotation2d yaw,
    SwerveModulePosition[] modulePositions,
    double accelXMps2,
    double accelYMps2,
    double pitchDegrees,
    double rollDegrees,
    SwerveModuleState[] moduleStates,
    double gyroOmegaRadPerSec,
    double[] turnVelocitiesRps) {

  /**
   * Convenience constructor omitting high-rate steer velocities when unavailable.
   *
   * @param timestampSeconds sample timestamp in seconds
   * @param yaw IMU robot heading
   * @param modulePositions 4-element array of wheel positions
   * @param accelXMps2 robot-frame +X linear acceleration (or NaN)
   * @param accelYMps2 robot-frame +Y linear acceleration (or NaN)
   * @param pitchDegrees chassis pitch in degrees
   * @param rollDegrees chassis roll in degrees
   * @param moduleStates optional 4-element array of wheel velocities (nullable)
   * @param gyroOmegaRadPerSec IMU yaw rate in rad/s (or NaN)
   */
  OdometrySample(
      double timestampSeconds,
      Rotation2d yaw,
      SwerveModulePosition[] modulePositions,
      double accelXMps2,
      double accelYMps2,
      double pitchDegrees,
      double rollDegrees,
      SwerveModuleState[] moduleStates,
      double gyroOmegaRadPerSec) {
    this(
        timestampSeconds,
        yaw,
        modulePositions,
        accelXMps2,
        accelYMps2,
        pitchDegrees,
        rollDegrees,
        moduleStates,
        gyroOmegaRadPerSec,
        null);
  }

  /**
   * Convenience constructor omitting high-rate module velocities and yaw rate for synthetic or
   * position-only odometry samples.
   *
   * @param timestampSeconds sample timestamp in seconds
   * @param yaw IMU robot heading
   * @param modulePositions 4-element array of wheel positions
   * @param accelXMps2 robot-frame +X linear acceleration (or NaN)
   * @param accelYMps2 robot-frame +Y linear acceleration (or NaN)
   * @param pitchDegrees chassis pitch in degrees
   * @param rollDegrees chassis roll in degrees
   */
  OdometrySample(
      double timestampSeconds,
      Rotation2d yaw,
      SwerveModulePosition[] modulePositions,
      double accelXMps2,
      double accelYMps2,
      double pitchDegrees,
      double rollDegrees) {
    this(
        timestampSeconds,
        yaw,
        modulePositions,
        accelXMps2,
        accelYMps2,
        pitchDegrees,
        rollDegrees,
        null,
        Double.NaN,
        null);
  }
}
