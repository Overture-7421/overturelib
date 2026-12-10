// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Pure gyro yaw-rate damping math for {@link MaintainHeadingCommand}.
 *
 * <p>When the driver's rotation input is inside {@code inputDeadband} and no aiming modifier owns
 * rotation, low-pass filters measured gyro angular velocity with a sign-and-magnitude clamp ({@code
 * |omega_filt| <= |omega_meas|}, reset on zero crossings) and commands a counter-rotation rate
 * proportional to the filtered rate beyond {@code omegaDeadbandRadPerSec}.
 *
 * <p>The low-pass filter rolls off gain well below unity at the closed-loop phase-crossover
 * frequency (~4-5 Hz) to prevent straight-line yaw hunting/jitter, while preserving strong DC
 * rejection against sustained weight-transfer drift. Because the filter clamps to instantaneous yaw
 * rate and resets when disarmed or crossing zero, it never stores an old heading setpoint and never
 * rebounds or snaps back after shooting or manual turns.
 */
public final class HeadingHoldMath {
  /** Default driver rotation input deadband below which yaw-rate damping engages. */
  public static final double kDefaultInputDeadband = 0.06;

  /** Default measured yaw-rate deadband suppressing stationary gyro noise, in rad/s (1.5 deg/s). */
  public static final double kDefaultOmegaDeadbandRadPerSec = Units.degreesToRadians(1.5);

  /** Default dimensionless DC gyro yaw-rate damping gain ({@code omega_cmd = -kD * excess}). */
  public static final double kDefaultDampingGain = 2.5;

  /**
   * Default low-pass filter time constant in seconds, rolling off 4-5 Hz phase-lag oscillation
   * while preserving DC drift rejection.
   */
  public static final double kDefaultFilterTimeConstantSeconds = 0.35;

  /** Default maximum corrective angular rate commanded by yaw-rate damping, in rad/s. */
  public static final double kDefaultMaxCorrectionRadPerSec = 2.0;

  /**
   * Tuning parameters for gyro yaw-rate damping ({@link HeadingHoldMath}).
   *
   * @param inputDeadband magnitude threshold on driver rotation input below which input is treated
   *     as neutral
   * @param omegaDeadbandRadPerSec minimum absolute filtered yaw rate before damping acts, in rad/s
   * @param dampingGain dimensionless proportional DC gain opposing sustained yaw rate
   * @param filterTimeConstantSeconds first-order low-pass time constant in seconds ({@code 0.0}
   *     disables filtering)
   * @param maxCorrectionRadPerSec symmetric saturation limit on corrective angular velocity, in
   *     rad/s
   */
  public record Config(
      double inputDeadband,
      double omegaDeadbandRadPerSec,
      double dampingGain,
      double filterTimeConstantSeconds,
      double maxCorrectionRadPerSec) {

    /**
     * Validates that all thresholds, time constants, and gains are finite and non-negative.
     *
     * @param inputDeadband driver rotation input deadband
     * @param omegaDeadbandRadPerSec gyro angular-velocity deadband in rad/s
     * @param dampingGain proportional DC yaw-rate damping gain
     * @param filterTimeConstantSeconds low-pass filter time constant in seconds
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
      if (!Double.isFinite(filterTimeConstantSeconds) || filterTimeConstantSeconds < 0.0) {
        throw new IllegalArgumentException("filterTimeConstantSeconds must be finite and >= 0");
      }
      if (!Double.isFinite(maxCorrectionRadPerSec) || maxCorrectionRadPerSec < 0.0) {
        throw new IllegalArgumentException("maxCorrectionRadPerSec must be finite and >= 0");
      }
    }

    /**
     * Returns standard competition defaults (0.06 stick deadband, 1.5 deg/s gyro deadband, gain
     * 2.5, 0.35 s low-pass time constant, 2.0 rad/s clamp).
     *
     * @return default yaw-rate damping configuration
     */
    public static Config defaults() {
      return new Config(
          kDefaultInputDeadband,
          kDefaultOmegaDeadbandRadPerSec,
          kDefaultDampingGain,
          kDefaultFilterTimeConstantSeconds,
          kDefaultMaxCorrectionRadPerSec);
    }

    /**
     * Returns a disabled yaw-rate damping configuration (zero gain and zero correction clamp).
     *
     * @return disabled yaw-rate damping configuration
     */
    public static Config disabled() {
      return new Config(kDefaultInputDeadband, 0.0, 0.0, 0.0, 0.0);
    }

    /**
     * Returns whether this configuration actively applies yaw-rate damping.
     *
     * @return {@code true} when both damping gain and correction limit are positive
     */
    public boolean isEnabled() {
      return dampingGain > 0.0 && maxCorrectionRadPerSec > 0.0;
    }
  }

  /**
   * Output of one yaw-rate damping evaluation step.
   *
   * @param active {@code true} when yaw-rate damping is armed
   * @param filteredOmegaRadPerSec updated sign-and-magnitude-clamped filtered gyro yaw rate, in
   *     rad/s
   * @param dampingOmegaRadPerSec corrective chassis angular velocity to command, in rad/s
   */
  public record Result(
      boolean active, double filteredOmegaRadPerSec, double dampingOmegaRadPerSec) {}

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
   * Advances the sign-and-magnitude-clamped low-pass yaw-rate damper by {@code dtSeconds} and
   * computes the corrective chassis angular velocity (rad/s).
   *
   * @param previousFilteredOmegaRadPerSec filtered yaw rate from the previous control tick, in
   *     rad/s
   * @param active {@code true} when enabled and no higher-priority aim modifier owns rotation
   * @param rotationInput driver rotation input (normalized stick or rad/s)
   * @param measuredOmegaRadPerSec measured chassis yaw angular velocity from the gyro, in rad/s
   * @param dtSeconds elapsed time since the previous tick, in seconds
   * @param config deadband, gain, filter time constant, and saturation configuration
   * @return updated filter state and corrective angular velocity
   */
  public static Result step(
      double previousFilteredOmegaRadPerSec,
      boolean active,
      double rotationInput,
      double measuredOmegaRadPerSec,
      double dtSeconds,
      Config config) {
    if (!config.isEnabled()
        || !isArmed(active, rotationInput, config)
        || !Double.isFinite(measuredOmegaRadPerSec)) {
      return new Result(false, 0.0, 0.0);
    }

    double prev =
        Double.isFinite(previousFilteredOmegaRadPerSec) ? previousFilteredOmegaRadPerSec : 0.0;
    double safeDt = Double.isFinite(dtSeconds) && dtSeconds > 0.0 ? Math.min(dtSeconds, 0.25) : 0.0;
    double tau = config.filterTimeConstantSeconds();
    double alpha = tau > 0.0 ? 1.0 - Math.exp(-safeDt / tau) : 1.0;
    double filtered = prev + alpha * (measuredOmegaRadPerSec - prev);

    // Clamp to instantaneous yaw rate with immediate zeroing on sign reversal so decelerating spins
    // never rebound and 4-5 Hz oscillations have minimal phase lag.
    if (measuredOmegaRadPerSec == 0.0 || filtered * measuredOmegaRadPerSec <= 0.0) {
      filtered = 0.0;
    } else if (Math.abs(filtered) > Math.abs(measuredOmegaRadPerSec)) {
      filtered = measuredOmegaRadPerSec;
    }

    double absFiltered = Math.abs(filtered);
    if (absFiltered <= config.omegaDeadbandRadPerSec()) {
      return new Result(true, filtered, 0.0);
    }
    double excess = Math.copySign(absFiltered - config.omegaDeadbandRadPerSec(), filtered);
    double dampingOmega =
        MathUtil.clamp(
            -config.dampingGain() * excess,
            -config.maxCorrectionRadPerSec(),
            config.maxCorrectionRadPerSec());
    return new Result(true, filtered, dampingOmega);
  }
}
