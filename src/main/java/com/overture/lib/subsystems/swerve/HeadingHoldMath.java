// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Pure stateless gyro yaw-rate damping math for {@link MaintainHeadingCommand}.
 *
 * <p>When the driver's rotation input is inside {@code inputDeadband} and no aiming modifier owns
 * rotation, computes a smooth counter-rotation rate proportional to measured gyro angular velocity
 * beyond {@code omegaDeadbandRadPerSec}. Unlike angle-latching heading hold, yaw-rate damping never
 * stores an old heading setpoint and therefore never snaps the robot back after shooting, releasing
 * the rotation stick, or taking a defender hit.
 */
public final class HeadingHoldMath {
  /** Default driver rotation input deadband below which yaw-rate damping engages. */
  public static final double kDefaultInputDeadband = 0.06;

  /** Default measured yaw-rate deadband suppressing stationary gyro noise, in rad/s (1.5 deg/s). */
  public static final double kDefaultOmegaDeadbandRadPerSec = Units.degreesToRadians(1.5);

  /** Default dimensionless gyro yaw-rate damping gain ({@code omega_cmd = -kD * omega_excess}). */
  public static final double kDefaultDampingGain = 2.0;

  /** Default maximum corrective angular rate commanded by yaw-rate damping, in rad/s. */
  public static final double kDefaultMaxCorrectionRadPerSec = 2.0;

  /**
   * Tuning parameters for gyro yaw-rate damping ({@link HeadingHoldMath}).
   *
   * @param inputDeadband magnitude threshold on driver rotation input below which input is treated
   *     as neutral
   * @param omegaDeadbandRadPerSec minimum absolute measured yaw rate before damping acts, in rad/s
   * @param dampingGain dimensionless proportional gain opposing measured yaw rate
   * @param maxCorrectionRadPerSec symmetric saturation limit on corrective angular velocity, in
   *     rad/s
   */
  public record Config(
      double inputDeadband,
      double omegaDeadbandRadPerSec,
      double dampingGain,
      double maxCorrectionRadPerSec) {

    /**
     * Validates that all thresholds and gains are finite and non-negative.
     *
     * @param inputDeadband driver rotation input deadband
     * @param omegaDeadbandRadPerSec gyro angular-velocity deadband in rad/s
     * @param dampingGain proportional yaw-rate damping gain
     * @param maxCorrectionRadPerSec symmetric saturation limit in rad/s
     */
    public Config {
      if (!Double.isFinite(inputDeadband) || inputDeadband < 0.0) {
        throw new IllegalArgumentException("inputDeadband must be finite and >= 0");
      }
      if (!Double.isFinite(omegaDeadbandRadPerSec) || omegaDeadbandRadPerSec < 0.0) {
        throw new IllegalArgumentException("omegaDeadbandRadPerSec must be finite and >= 0");
      }
      if (!Double.isFinite(dampingGain) || dampingGain < 0.0) {
        throw new IllegalArgumentException("dampingGain must be finite and >= 0");
      }
      if (!Double.isFinite(maxCorrectionRadPerSec) || maxCorrectionRadPerSec < 0.0) {
        throw new IllegalArgumentException("maxCorrectionRadPerSec must be finite and >= 0");
      }
    }

    /**
     * Returns standard competition defaults (0.06 stick deadband, 1.5 deg/s gyro deadband, gain
     * 2.0, 2.0 rad/s clamp).
     *
     * @return default yaw-rate damping configuration
     */
    public static Config defaults() {
      return new Config(
          kDefaultInputDeadband,
          kDefaultOmegaDeadbandRadPerSec,
          kDefaultDampingGain,
          kDefaultMaxCorrectionRadPerSec);
    }
  }

  /** Utility class; not instantiable. */
  private HeadingHoldMath() {}

  /**
   * Returns whether gyro yaw-rate damping is armed (robot enabled, no external aim override, and
   * driver rotation stick centered inside {@code inputDeadband}).
   *
   * @param active {@code true} when enabled and no higher-priority aim modifier owns rotation
   * @param rotationInput driver rotation input (normalized stick or rad/s)
   * @param config deadband and gain configuration
   * @return {@code true} when yaw-rate damping is armed
   */
  public static boolean isArmed(boolean active, double rotationInput, Config config) {
    Objects.requireNonNull(config, "config");
    return active
        && Double.isFinite(rotationInput)
        && Math.abs(rotationInput) <= config.inputDeadband();
  }

  /**
   * Computes the corrective chassis angular velocity (rad/s) opposing unwanted measured yaw rate.
   * Returns {@code 0.0} whenever damping is disarmed or measured yaw rate is within the gyro
   * deadband.
   *
   * @param active {@code true} when enabled and no higher-priority aim modifier owns rotation
   * @param rotationInput driver rotation input (normalized stick or rad/s)
   * @param measuredOmegaRadPerSec measured chassis yaw angular velocity from the gyro, in rad/s
   * @param config deadband, gain, and saturation configuration
   * @return corrective chassis angular velocity, in rad/s
   */
  public static double computeDampingOmega(
      boolean active, double rotationInput, double measuredOmegaRadPerSec, Config config) {
    if (!isArmed(active, rotationInput, config) || !Double.isFinite(measuredOmegaRadPerSec)) {
      return 0.0;
    }
    double absOmega = Math.abs(measuredOmegaRadPerSec);
    if (absOmega <= config.omegaDeadbandRadPerSec()) {
      return 0.0;
    }
    double excess =
        Math.copySign(absOmega - config.omegaDeadbandRadPerSec(), measuredOmegaRadPerSec);
    return MathUtil.clamp(
        -config.dampingGain() * excess,
        -config.maxCorrectionRadPerSec(),
        config.maxCorrectionRadPerSec());
  }
}
