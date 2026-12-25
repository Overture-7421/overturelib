// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems;

/**
 * Operator policy controlling motor neutral mode while the robot is disabled across both the swerve
 * chassis and default mechanisms.
 *
 * <p>Enabled control always restores active neutral mode (typically Brake) regardless of the
 * selected request so drivers never lose braking or holding force during a match.
 */
public enum CoastRequest {
  /**
   * Automatically switches motors to Coast mode after the robot has been disabled and at rest for
   * 0.5 s (staying latched in Coast if pushed by hand while disabled) and immediately restores
   * active neutral mode upon enable.
   */
  AUTOMATIC,

  /** Keeps motors in active neutral mode (typically Brake) at all times, including disabled. */
  ALWAYS_BRAKE,

  /**
   * Forces motors into Coast mode immediately whenever disabled (for example while lining up on the
   * field or working in the pit), while still restoring active neutral mode whenever enabled.
   */
  ALWAYS_COAST
}
