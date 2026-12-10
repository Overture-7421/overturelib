// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Describes an extra <em>follower</em> TalonFX motor physically bolted to the same shaft or gearbox
 * as a mechanism's main (<em>leader</em>) motor on the same CAN bus.
 *
 * <p>When a mechanism uses two or more motors together (like a 2-motor elevator or 4-motor
 * shooter), the leader runs all the control math and every follower automatically mirrors its
 * voltage output so the motors share the load instead of fighting each other.
 *
 * @param canId unique CAN bus ID number of the follower TalonFX (0 or higher)
 * @param opposed {@code true} if this motor is mounted facing opposite the leader so its shaft must
 *     spin the reverse way to push the mechanism in the same direction; {@code false} if mounted
 *     the same way as the leader
 */
public record FollowerConfig(int canId, boolean opposed) {
  /**
   * Validates that {@code canId} is not negative.
   *
   * @param canId follower motor CAN ID
   * @param opposed whether the follower spins opposed to the leader
   * @throws IllegalArgumentException if {@code canId < 0}
   */
  public FollowerConfig {
    if (canId < 0) {
      throw new IllegalArgumentException("Follower CAN ID must be non-negative: " + canId);
    }
  }

  /**
   * Creates a follower that spins in the exact same direction as the leader motor (mounted facing
   * the same way on the gearbox).
   *
   * @param canId CAN device ID of the follower TalonFX
   * @return aligned {@code FollowerConfig}
   */
  public static FollowerConfig aligned(int canId) {
    return new FollowerConfig(canId, false);
  }

  /**
   * Creates a follower that spins opposite to the leader motor (use when the motor is mounted
   * mirrored on the other side of a shaft or gearbox so both motors push the mechanism together).
   *
   * @param canId CAN device ID of the follower TalonFX
   * @return opposed {@code FollowerConfig}
   */
  public static FollowerConfig opposed(int canId) {
    return new FollowerConfig(canId, true);
  }
}
