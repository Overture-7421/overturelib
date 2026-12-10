// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Settings for <em>hard-stop homing</em> on an elevator, arm, shooter hood, or turret.
 *
 * <p>What is hard-stop homing? When a mechanism has no absolute encoder, the motor forgets its
 * physical position whenever the robot powers off. Hard-stop homing finds the true zero
 * automatically by gently pushing the mechanism at low voltage into a solid physical stop (like the
 * bottom bumper of an elevator or the bottom stop of a hood). Once the mechanism stops moving (and
 * optionally its <em>stator current</em> rises from pushing against the stop) for a steady
 * <em>settle/debounce time</em>, the code stops the motor and resets the encoder to the known stop
 * position.
 *
 * @param homingVoltage gentle constant voltage applied while moving toward the physical stop
 *     (usually a small negative value like {@code -1.5 V} so nothing bends or breaks on impact)
 * @param velocityThresholdUnitsPerSec slowest speed counted as "stopped against the hard stop"
 *     (meters/sec for elevators, degrees/sec for arms and turrets)
 * @param minStatorCurrentAmps optional minimum motor <em>stator current</em> (torque current inside
 *     the motor windings) required alongside low speed so friction mid-travel does not fool the
 *     detector ({@code 0.0} checks speed only)
 * @param settleTimeSeconds continuous wait (<em>debounce / dwell</em>) time in seconds that contact
 *     must last before zeroing the sensor
 * @param homedPositionUnits known physical position of the hard stop (for example, {@code 0.0}
 *     meters or {@code 0.0} degrees)
 * @param requireHomingBeforeClosedLoop if {@code true}, automatic position commands refuse to move
 *     until homing finishes (or {@code resetPosition} is called), protecting mechanisms that could
 *     crash if zero is unknown
 */
public record HomingConfig(
    double homingVoltage,
    double velocityThresholdUnitsPerSec,
    double minStatorCurrentAmps,
    double settleTimeSeconds,
    double homedPositionUnits,
    boolean requireHomingBeforeClosedLoop) {

  /**
   * Validates that voltage is non-zero, thresholds are non-negative, and settle time is positive.
   *
   * @param homingVoltage open-loop homing voltage in volts
   * @param velocityThresholdUnitsPerSec maximum speed counted as stopped
   * @param minStatorCurrentAmps optional minimum stator current threshold in amps
   * @param settleTimeSeconds required continuous contact dwell time in seconds
   * @param homedPositionUnits known physical stop position in user units
   * @param requireHomingBeforeClosedLoop whether closed-loop targets block until homed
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
   * Creates a simple velocity-based hard-stop homing configuration (detects the stop when speed
   * drops below {@code velocityThresholdUnitsPerSec} for {@code settleTimeSeconds}, without
   * requiring stator current gating or blocking closed-loop before homing).
   *
   * @param homingVoltage gentle open-loop homing voltage in volts (for example, {@code -1.5})
   * @param velocityThresholdUnitsPerSec maximum speed still counted as stopped (m/s or deg/s)
   * @param settleTimeSeconds continuous dwell time before zeroing, in seconds (for example, {@code
   *     0.15})
   * @param homedPositionUnits known physical position at the hard stop (m or deg)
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
   * Returns a copy that ALSO requires peak motor <em>stator current</em> (the torque-producing
   * current inside the motor windings) to reach at least {@code amps} before declaring contact. Use
   * this on heavy mechanisms so sticky friction does not trigger homing early.
   *
   * @param amps minimum stator current in amps confirming the motor is pressing against the stop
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
   * Returns a copy choosing whether closed-loop position commands should wait (stay inactive) until
   * homing completes. Set {@code true} on mechanisms like a shooter hood that should never run to
   * position targets until zero has been confirmed.
   *
   * @param required {@code true} to block closed-loop targets until homed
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
