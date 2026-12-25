// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * A per-loop modifier that rewrites the requested robot-relative chassis speeds using fresh {@link
 * ChassisState}.
 *
 * <p>Modifiers are asserted per loop and expire automatically on the next loop if not re-asserted,
 * so interrupted commands can never leave stale heading locks or speed caps stuck on the chassis.
 */
@FunctionalInterface
public interface SpeedModifier {
  /**
   * Modifies {@code desired} in place for the current loop using fresh {@code state}. Pass a lambda
   * to {@link SwerveChassis#addSpeedModifier(SpeedModifier)} when building custom drive assists
   * (such as slow mode, heading lock, or wall-alignment nudges) that layer on top of normal driver
   * input without taking exclusive ownership of the chassis.
   *
   * @param desired robot-relative speeds requested for this loop (mutate in place)
   * @param state fresh chassis pose, measured speeds, accelerations, and timing for this loop
   */
  void apply(ChassisVelocities desired, ChassisState state);
}
