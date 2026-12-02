// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

/** Timing constants shared across the library. */
public final class RobotConstants {
  private RobotConstants() {}

  /**
   * Default control loop period, in seconds ({@code 20 ms}, matching {@link
   * edu.wpi.first.wpilibj.TimedRobot}).
   *
   * <p>Anywhere the real period matters the library measures elapsed loop time directly and uses
   * this constant only as the fallback when dt is out of bounds.
   */
  public static final double kLoopTime = 0.02;
}
