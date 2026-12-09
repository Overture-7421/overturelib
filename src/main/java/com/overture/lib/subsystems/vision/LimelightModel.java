// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

/**
 * Hardware generation of a Limelight camera, used to account for yaw transport latency in MegaTag2
 * cross-range noise when the robot is spinning.
 */
public enum LimelightModel {
  /** Limelight 3 (uses external robot orientation over NetworkTables; ~15 ms yaw lag). */
  LL3(0.015),

  /** Limelight 3A (uses external robot orientation over NetworkTables; ~15 ms yaw lag). */
  LL3A(0.015),

  /** Limelight 3G (uses external robot orientation over NetworkTables; ~15 ms yaw lag). */
  LL3G(0.015),

  /** Limelight 4 (uses built-in 1 kHz IMU in Mode 4 assist; ~3 ms effective yaw lag). */
  LL4(0.003);

  /** Conservative default yaw latency when no hardware model is specified, in seconds. */
  public static final double kDefaultYawLatencySeconds = 0.015;

  private final double yawLatencySeconds;

  /** Creates a model entry with its nominal MegaTag2 yaw transport latency in seconds. */
  LimelightModel(double yawLatencySeconds) {
    this.yawLatencySeconds = yawLatencySeconds;
  }

  /**
   * Returns the nominal MegaTag2 yaw latency for this Limelight model, in seconds. Used by {@link
   * OverVision} to scale cross-range noise while spinning so stale gyro headings do not pull the
   * pose estimate sideways.
   *
   * @return yaw latency, in seconds
   */
  public double getYawLatencySeconds() {
    return yawLatencySeconds;
  }
}
