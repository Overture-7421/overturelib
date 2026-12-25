// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import org.wpilib.math.kinematics.ChassisVelocities;

/** Package-private pure kinematics magnitude helpers for vision yaw-watchdog gating. */
final class VisionSpeedMath {
  /** Utility class; not instantiable. */
  private VisionSpeedMath() {}

  /**
   * Returns planar translational speed magnitude {@code sqrt(vx^2 + vy^2)}, in m/s.
   *
   * @param speeds chassis velocities
   * @return planar linear speed, in m/s
   */
  static double planarSpeedMetersPerSecond(ChassisVelocities speeds) {
    return Math.hypot(speeds.vx, speeds.vy);
  }
}
