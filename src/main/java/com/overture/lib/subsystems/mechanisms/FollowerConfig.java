// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Immutable wiring descriptor for a follower TalonFX mechanically linked to a mechanism's leader
 * motor on the same CAN bus.
 *
 * @param canId CAN device ID of the follower TalonFX (non-negative)
 * @param opposed {@code true} if mounted mirrored/opposed to the leader shaft, {@code false} if
 *     aligned with the leader
 */
public record FollowerConfig(int canId, boolean opposed) {
  /**
   * Validates that {@code canId} is non-negative.
   *
   * @throws IllegalArgumentException if {@code canId < 0}
   */
  public FollowerConfig {
    if (canId < 0) {
      throw new IllegalArgumentException("Follower CAN ID must be non-negative: " + canId);
    }
  }

  /**
   * Creates an aligned follower spinning in the same direction as the leader motor.
   *
   * @param canId CAN device ID of the follower TalonFX
   * @return aligned {@code FollowerConfig}
   */
  public static FollowerConfig aligned(int canId) {
    return new FollowerConfig(canId, false);
  }

  /**
   * Creates an opposed follower spinning opposite to the leader motor (for mirrored gearboxes).
   *
   * @param canId CAN device ID of the follower TalonFX
   * @return opposed {@code FollowerConfig}
   */
  public static FollowerConfig opposed(int canId) {
    return new FollowerConfig(canId, true);
  }
}
