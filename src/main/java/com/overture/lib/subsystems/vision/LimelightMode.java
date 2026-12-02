// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

/** Which Limelight botpose pipeline estimate {@link OverVision} consumes while enabled. */
public enum LimelightMode {
  /** Full 3D AprilTag PnP where rotation is solved from tag geometry alone. */
  MEGA_TAG_1,

  /** Gyro-constrained AprilTag solve using the robot orientation sent by the chassis. */
  MEGA_TAG_2
}
