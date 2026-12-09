// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

/** Timing constants shared across the library. */
public final class RobotConstants {
  /** Utility class; not instantiable. */
  private RobotConstants() {}

  /**
   * Nominal control loop period, in seconds ({@code 0.02 s} = 50 Hz), matching {@link
   * edu.wpi.first.wpilibj.TimedRobot}'s default. Use this as a fallback timestep when initializing
   * filters, rate limiters, or discrete-time controllers before a measured {@code dt} is available.
   */
  public static final double kLoopTime = 0.02;
}
