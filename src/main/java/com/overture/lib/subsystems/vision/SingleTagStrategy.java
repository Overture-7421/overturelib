// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

/**
 * Fallback pose estimation strategy used by PhotonVision cameras when fewer than two AprilTags are
 * solved by coprocessor multi-tag PnP.
 */
public enum SingleTagStrategy {
  /** Selects the single-tag PnP solution with the lowest reprojection ambiguity. */
  LOWEST_AMBIGUITY,

  /**
   * Computes planar translation trigonometrically from tag distance and the time-interpolated robot
   * heading, avoiding single-tag PnP ambiguity flips at long range.
   */
  TRIG_SOLVE
}
