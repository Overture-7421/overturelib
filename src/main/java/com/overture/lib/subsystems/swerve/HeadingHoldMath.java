// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Pure stateless latch and settle-time logic for driver maintain-heading assist ({@link
 * MaintainHeadingCommand}).
 *
 * <p>Latches the robot's current heading once driver rotation input has remained inside {@code
 * inputDeadband} and measured yaw rate has remained below {@code maxSettleOmegaRadPerSec} for
 * {@code settleTimeSeconds}. Once latched, external disturbances (such as defender collisions) do
 * not break the hold; only deliberate driver rotation input, an active aiming override, or robot
 * disable releases the latch.
 */
public final class HeadingHoldMath {
  /** Default driver rotation input deadband below which heading hold may latch. */
  public static final double kDefaultInputDeadband = 0.05;

  /** Default maximum yaw rate allowed during settle countdown, in rad/s (10 deg/s). */
  public static final double kDefaultMaxSettleOmegaRadPerSec = Units.degreesToRadians(10.0);

  /** Default settle dwell duration before latching the current heading, in seconds. */
  public static final double kDefaultSettleTimeSeconds = 0.25;

  /**
   * Tuning parameters for {@link HeadingHoldMath}.
   *
   * @param inputDeadband magnitude threshold on driver rotation input below which input is treated
   *     as zero
   * @param maxSettleOmegaRadPerSec maximum absolute measured yaw rate while settling, in rad/s
   * @param settleTimeSeconds continuous calm time required before latching heading, in seconds
   */
  public record Config(
      double inputDeadband, double maxSettleOmegaRadPerSec, double settleTimeSeconds) {

    /**
     * Validates that all thresholds are finite and non-negative.
     *
     * @param inputDeadband driver rotation input deadband
     * @param maxSettleOmegaRadPerSec maximum yaw rate while settling in rad/s
     * @param settleTimeSeconds calm dwell time before latching in seconds
     */
    public Config {
      if (!Double.isFinite(inputDeadband) || inputDeadband < 0.0) {
        throw new IllegalArgumentException("inputDeadband must be finite and >= 0");
      }
      if (!Double.isFinite(maxSettleOmegaRadPerSec) || maxSettleOmegaRadPerSec < 0.0) {
        throw new IllegalArgumentException("maxSettleOmegaRadPerSec must be finite and >= 0");
      }
      if (!Double.isFinite(settleTimeSeconds) || settleTimeSeconds < 0.0) {
        throw new IllegalArgumentException("settleTimeSeconds must be finite and >= 0");
      }
    }

    /**
     * Returns the standard competition defaults (0.05 input deadband, 10 deg/s settle rate, 0.25 s
     * settle time). Use this for typical teleop driving without custom tuning.
     *
     * @return default heading-hold configuration
     */
    public static Config defaults() {
      return new Config(
          kDefaultInputDeadband, kDefaultMaxSettleOmegaRadPerSec, kDefaultSettleTimeSeconds);
    }
  }

  /**
   * Immutable state snapshot of the heading-hold state machine.
   *
   * @param holding {@code true} when actively holding {@code latchedHeading}
   * @param latchedHeading field-relative heading captured on latch
   * @param settleSeconds accumulated calm time while waiting to latch, in seconds
   */
  public record State(boolean holding, Rotation2d latchedHeading, double settleSeconds) {
    /**
     * Returns an unlatched initial state seeded with {@code initialHeading}.
     *
     * @param initialHeading starting robot heading
     * @return unlatched initial state
     */
    public static State unlatched(Rotation2d initialHeading) {
      return new State(false, Objects.requireNonNull(initialHeading, "initialHeading"), 0.0);
    }
  }

  /** Utility class; not instantiable. */
  private HeadingHoldMath() {}

  /**
   * Advances the maintain-heading state machine by {@code dtSeconds}. Use this each control loop to
   * decide whether to hold the latched heading or yield control back to the driver.
   *
   * @param previous state from the previous control tick
   * @param enabled {@code true} when the robot is enabled and no higher-priority aim modifier owns
   *     rotation
   * @param rotationInput driver rotation input (normalized stick or rad/s)
   * @param measuredOmegaRadPerSec measured chassis yaw rate, in rad/s
   * @param currentHeading current estimated field-relative robot heading
   * @param dtSeconds elapsed time since the previous tick, in seconds
   * @param config deadband and settle-time thresholds
   * @return updated heading-hold state
   */
  public static State step(
      State previous,
      boolean enabled,
      double rotationInput,
      double measuredOmegaRadPerSec,
      Rotation2d currentHeading,
      double dtSeconds,
      Config config) {
    Objects.requireNonNull(previous, "previous");
    Objects.requireNonNull(currentHeading, "currentHeading");
    Objects.requireNonNull(config, "config");

    boolean driverCommanding =
        !Double.isFinite(rotationInput) || Math.abs(rotationInput) > config.inputDeadband();
    if (!enabled || driverCommanding) {
      return State.unlatched(currentHeading);
    }
    if (previous.holding()) {
      return previous;
    }

    double safeDt = Double.isFinite(dtSeconds) && dtSeconds > 0.0 ? Math.min(dtSeconds, 0.25) : 0.0;
    boolean calm =
        Double.isFinite(measuredOmegaRadPerSec)
            && Math.abs(measuredOmegaRadPerSec) <= config.maxSettleOmegaRadPerSec();
    if (!calm) {
      return State.unlatched(currentHeading);
    }

    double nextSettle = previous.settleSeconds() + safeDt;
    if (nextSettle >= config.settleTimeSeconds()) {
      return new State(true, currentHeading, config.settleTimeSeconds());
    }
    return new State(false, currentHeading, nextSettle);
  }
}
