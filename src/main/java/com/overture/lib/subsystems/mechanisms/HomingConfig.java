// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Immutable configuration for hard-stop velocity/current homing on an elevator, arm, hood, or
 * turret (for example, gently driving a shooter hood or elevator down into its zero stop until
 * velocity settles and optionally stator current rises).
 *
 * @param homingVoltage open-loop voltage applied while seeking the hard stop (typically negative,
 *     e.g. {@code -1.5 V})
 * @param velocityThresholdUnitsPerSec maximum absolute speed considered settled against the stop
 *     (m/s for elevators, deg/s for arms and turrets)
 * @param minStatorCurrentAmps optional minimum peak stator current required alongside low speed
 *     ({@code 0.0} disables current gating)
 * @param settleTimeSeconds continuous contact dwell required before declaring homed, in seconds
 * @param homedPositionUnits known physical position at the hard stop (meters for elevators, degrees
 *     for arms and turrets)
 * @param requireHomingBeforeClosedLoop when {@code true}, closed-loop position targets wait at
 *     neutral until homing succeeds or {@code resetPosition} is called
 */
public record HomingConfig(
    double homingVoltage,
    double velocityThresholdUnitsPerSec,
    double minStatorCurrentAmps,
    double settleTimeSeconds,
    double homedPositionUnits,
    boolean requireHomingBeforeClosedLoop) {

  /**
   * Validates all homing thresholds and timing bounds.
   *
   * @throws IllegalArgumentException if any threshold is non-finite or out of range
   */
  public HomingConfig {
    if (!Double.isFinite(homingVoltage) || Math.abs(homingVoltage) < 1e-3) {
      throw new IllegalArgumentException(
          "homingVoltage must be finite and non-zero: " + homingVoltage);
    }
    if (!Double.isFinite(velocityThresholdUnitsPerSec) || velocityThresholdUnitsPerSec < 0.0) {
      throw new IllegalArgumentException(
          "velocityThresholdUnitsPerSec must be non-negative: " + velocityThresholdUnitsPerSec);
    }
    if (!Double.isFinite(minStatorCurrentAmps) || minStatorCurrentAmps < 0.0) {
      throw new IllegalArgumentException(
          "minStatorCurrentAmps must be non-negative: " + minStatorCurrentAmps);
    }
    if (!Double.isFinite(settleTimeSeconds) || settleTimeSeconds <= 0.0) {
      throw new IllegalArgumentException(
          "settleTimeSeconds must be positive: " + settleTimeSeconds);
    }
    if (!Double.isFinite(homedPositionUnits)) {
      throw new IllegalArgumentException(
          "homedPositionUnits must be finite: " + homedPositionUnits);
    }
  }

  /**
   * Creates a velocity-settled hard-stop homing config that does not block closed-loop before
   * homing.
   *
   * @param homingVoltage open-loop homing voltage in volts
   * @param velocityThresholdUnitsPerSec maximum stopped speed (m/s or deg/s)
   * @param settleTimeSeconds continuous dwell before zeroing, in seconds
   * @param homedPositionUnits known position at the hard stop (m or deg)
   * @return immutable {@code HomingConfig}
   */
  public static HomingConfig velocitySettled(
      double homingVoltage,
      double velocityThresholdUnitsPerSec,
      double settleTimeSeconds,
      double homedPositionUnits) {
    return new HomingConfig(
        homingVoltage,
        velocityThresholdUnitsPerSec,
        0.0,
        settleTimeSeconds,
        homedPositionUnits,
        false);
  }

  /**
   * Returns a copy requiring stator current to reach at least {@code amps} alongside low speed.
   *
   * @param amps minimum peak stator current in amps
   * @return updated {@code HomingConfig}
   */
  public HomingConfig withMinStatorCurrentAmps(double amps) {
    return new HomingConfig(
        homingVoltage,
        velocityThresholdUnitsPerSec,
        amps,
        settleTimeSeconds,
        homedPositionUnits,
        requireHomingBeforeClosedLoop);
  }

  /**
   * Returns a copy controlling whether closed-loop setpoints wait until homing completes.
   *
   * @param required {@code true} to hold neutral until homed
   * @return updated {@code HomingConfig}
   */
  public HomingConfig withRequireHomingBeforeClosedLoop(boolean required) {
    return new HomingConfig(
        homingVoltage,
        velocityThresholdUnitsPerSec,
        minStatorCurrentAmps,
        settleTimeSeconds,
        homedPositionUnits,
        required);
  }
}
