// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/**
 * Operator policy controlling swerve drive/steer neutral mode while the robot is disabled.
 *
 * <p>Enabled control always forces Brake mode regardless of the selected request so drivers never
 * lose braking during a match. Pass a value to {@link SwerveChassis#setCoastRequest(CoastRequest)}
 * to override the default {@link #AUTOMATIC} behavior.
 */
public enum CoastRequest {
  /**
   * Automatically switches swerve motors to Coast mode after the robot has been disabled and at
   * rest for 0.5 s (staying in Coast if pushed while disabled) and immediately restores Brake mode
   * upon enable.
   */
  AUTOMATIC,

  /** Keeps swerve motors in Brake mode at all times, including while disabled. */
  ALWAYS_BRAKE,

  /**
   * Forces swerve motors into Coast mode immediately whenever disabled (for example while lining up
   * on the field or working in the pit), while still forcing Brake mode whenever enabled.
   */
  ALWAYS_COAST
}
