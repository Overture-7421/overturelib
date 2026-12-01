// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.ChassisAccels;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Immutable snapshot of the drivetrain's fresh state for the current control loop.
 *
 * <p>Passed to every {@link SpeedModifier} after sensors and odometry have updated, eliminating
 * 1-loop stale poses and chassis back-references.
 *
 * @param pose current estimated field pose
 * @param measuredSpeeds current robot-relative chassis velocities
 * @param measuredAccels current robot-relative chassis accelerations
 * @param dtSeconds elapsed time since the previous loop, in seconds
 * @param timestampSeconds current monotonic timestamp, in seconds
 */
public record ChassisState(
    Pose2d pose,
    ChassisVelocities measuredSpeeds,
    ChassisAccels measuredAccels,
    double dtSeconds,
    double timestampSeconds) {}
