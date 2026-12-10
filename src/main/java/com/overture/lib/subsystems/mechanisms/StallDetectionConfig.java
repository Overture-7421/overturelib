// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Immutable configuration for current- and velocity-based stall or game-piece detection on a {@link
 * RollerMechanism}.
 *
 * @param statorCurrentThresholdAmps minimum peak stator current indicating contact or stall, in
 *     amps
 * @param maxVelocityRps maximum absolute roller speed considered stalled in rotations per second
 *     (pass {@link Double#POSITIVE_INFINITY} for pure current-based detection)
 * @param debounceSeconds continuous dwell required before declaring stalled, in seconds
 */
public record StallDetectionConfig(
    double statorCurrentThresholdAmps, double maxVelocityRps, double debounceSeconds) {

  /**
   * Validates positive current threshold, non-negative velocity ceiling, and positive debounce.
   *
   * @throws IllegalArgumentException if any threshold is invalid
   */
  public StallDetectionConfig {
    if (!Double.isFinite(statorCurrentThresholdAmps) || statorCurrentThresholdAmps <= 0.0) {
      throw new IllegalArgumentException(
          "statorCurrentThresholdAmps must be positive: " + statorCurrentThresholdAmps);
    }
    if (Double.isNaN(maxVelocityRps) || maxVelocityRps < 0.0) {
      throw new IllegalArgumentException("maxVelocityRps must be non-negative: " + maxVelocityRps);
    }
    if (!Double.isFinite(debounceSeconds) || debounceSeconds < 0.0) {
      throw new IllegalArgumentException(
          "debounceSeconds must be non-negative: " + debounceSeconds);
    }
  }

  /**
   * Creates a current-only game-piece / stall detector with no velocity ceiling.
   *
   * @param statorCurrentThresholdAmps minimum stator current in amps
   * @param debounceSeconds continuous dwell time in seconds
   * @return immutable {@code StallDetectionConfig}
   */
  public static StallDetectionConfig currentOnly(
      double statorCurrentThresholdAmps, double debounceSeconds) {
    return new StallDetectionConfig(
        statorCurrentThresholdAmps, Double.POSITIVE_INFINITY, debounceSeconds);
  }
}
