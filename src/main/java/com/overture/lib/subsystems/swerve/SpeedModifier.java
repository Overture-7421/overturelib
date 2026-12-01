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
   * Modifies {@code desired} in place for the current loop.
   *
   * @param desired robot-relative speeds requested for this loop
   * @param state fresh chassis state for this loop
   */
  void apply(ChassisVelocities desired, ChassisState state);
}
