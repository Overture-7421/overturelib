// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * Immutable timestamped odometry snapshot captured by {@link OdometrySampler} at high rate (250 Hz)
 * for chronological replay into {@link com.overture.lib.math.SlipAwarePoseEstimator}.
 *
 * @param timestampSeconds sample timestamp on the chassis FPGA/monotonic clock, in seconds
 * @param yaw latency-compensated robot heading from the IMU
 * @param modulePositions 4-element array of wheel positions (FL, FR, BL, BR)
 * @param accelXMps2 gravity-compensated robot-frame +X linear acceleration, in m/s^2 (or NaN)
 * @param accelYMps2 gravity-compensated robot-frame +Y linear acceleration, in m/s^2 (or NaN)
 * @param pitchDegrees chassis pitch angle from the IMU, in degrees
 * @param rollDegrees chassis roll angle from the IMU, in degrees
 */
record OdometrySample(
    double timestampSeconds,
    Rotation2d yaw,
    SwerveModulePosition[] modulePositions,
    double accelXMps2,
    double accelYMps2,
    double pitchDegrees,
    double rollDegrees) {}
