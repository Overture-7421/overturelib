// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

/** Kind of vision coprocessor backing a camera in {@link OverVision}. */
public enum CameraKind {
  /** A Limelight smart camera publishing MegaTag1 / MegaTag2 estimates over NetworkTables. */
  LIMELIGHT,

  /** A PhotonVision coprocessor camera evaluated through {@code PhotonPoseEstimator}. */
  PHOTON_VISION
}
