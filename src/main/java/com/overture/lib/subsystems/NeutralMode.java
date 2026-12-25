// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems;

/**
 * Library-owned motor neutral behavior applied when commanded output is zero volts.
 *
 * <p>Hardware adapters (such as Phoenix 6 mechanism and swerve module I/O) translate this value
 * into their vendor neutral-mode setting so declarative subsystem configurations stay vendor-free.
 */
public enum NeutralMode {
  /** Electrically resists shaft motion at zero volts (best for elevators, arms, turrets, drive). */
  BRAKE,

  /** Allows the shaft to spin freely at zero volts (best for fast flywheels and intake rollers). */
  COAST
}
