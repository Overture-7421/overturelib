// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Settings for detecting when a {@link RollerMechanism} has grabbed a game piece or jammed without
 * needing a separate optical sensor.
 *
 * <p>How it works: when a spinning intake roller pulls in a game piece and holds it against a stop,
 * the roller slows down (<em>stalls</em>) while the motor's <em>stator current</em> (the
 * torque-producing current inside the motor windings) spikes. Requiring that condition to last for
 * {@code debounceSeconds} ignores brief startup current spikes when the motor first turns on.
 *
 * @param statorCurrentThresholdAmps minimum peak motor stator current (in amps) that signals a game
 *     piece or jam
 * @param maxVelocityRps highest roller spin speed (in rotations per second) still considered
 *     stalled; pass {@link Double#POSITIVE_INFINITY} to trigger on high current alone
 * @param debounceSeconds continuous <em>debounce</em> (wait) time in seconds that the stall must
 *     last before {@link RollerMechanism#isStalled()} turns {@code true}
 */
public record StallDetectionConfig(
    double statorCurrentThresholdAmps, double maxVelocityRps, double debounceSeconds) {

  /**
   * Validates that current threshold is positive and velocity and debounce thresholds are
   * non-negative.
   *
   * @param statorCurrentThresholdAmps minimum stator current threshold in amps
   * @param maxVelocityRps maximum velocity counted as stalled in RPS
   * @param debounceSeconds continuous dwell time before declaring stall in seconds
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
   * Creates a current-only game-piece / stall detector that triggers whenever peak stator current
   * stays at or above {@code statorCurrentThresholdAmps} for {@code debounceSeconds}, regardless of
   * roller speed.
   *
   * @param statorCurrentThresholdAmps minimum stator current indicating piece contact, in amps
   * @param debounceSeconds continuous wait time (in seconds) to ignore brief startup spikes
   * @return immutable {@code StallDetectionConfig}
   */
  public static StallDetectionConfig currentOnly(
      double statorCurrentThresholdAmps, double debounceSeconds) {
    return new StallDetectionConfig(
        statorCurrentThresholdAmps, Double.POSITIVE_INFINITY, debounceSeconds);
  }
}
