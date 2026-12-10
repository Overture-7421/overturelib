// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.sensors.CanCoderConfig;
import java.util.Objects;

/**
 * Settings for attaching a single external <em>absolute encoder</em> (a magnetic CANcoder that
 * always remembers its shaft angle even after the robot is powered off) to an arm, wrist, intake
 * pivot, hood, elevator, or turret.
 *
 * <p>Unlike the motor's built-in sensor (which starts at 0 every time the robot turns on), an
 * absolute encoder knows the mechanism's real angle immediately on boot so students do not have to
 * manually zero the mechanism before every match.
 *
 * @param canCoder CANcoder CAN ID, zeroing magnet offset, direction, and wrap-around point
 * @param mode how the TalonFX uses the CANcoder (fused, remote, or startup-seed only)
 * @param rotorToSensorRatio how many turns the motor shaft spins per 1 turn of the CANcoder shaft
 *     (needed only for {@link FeedbackMode#FUSED_CANCODER})
 * @param sensorToMechanismRatio how many turns the CANcoder shaft spins per 1 turn of the mechanism
 *     itself (use {@code 1.0} if the CANcoder is mounted directly on the pivot axle)
 */
public record AbsoluteEncoderConfig(
    CanCoderConfig canCoder,
    FeedbackMode mode,
    double rotorToSensorRatio,
    double sensorToMechanismRatio) {

  /**
   * Chooses how a single {@link com.overture.lib.sensors.OverCANCoder} connects to the leader
   * TalonFX motor controller.
   */
  public enum FeedbackMode {
    /**
     * Phoenix Pro <em>FusedCANcoder</em> mode: combines the fast, high-resolution motor rotor
     * sensor with the drift-free absolute CANcoder inside the TalonFX. Best choice when you have a
     * Phoenix Pro license and a CANcoder mounted on the mechanism shaft.
     */
    FUSED_CANCODER,

    /**
     * <em>RemoteCANcoder</em> mode: tells the TalonFX to run its position control loop directly off
     * the CANcoder's CAN messages instead of the internal rotor sensor (does not require Phoenix
     * Pro, slightly slower feedback rate than fused).
     */
    REMOTE_CANCODER,

    /**
     * Reads the CANcoder once when the robot turns on to set (<em>seed</em>) the motor's starting
     * angle, then runs closed-loop control on the fast built-in motor sensor. Works without Phoenix
     * Pro and avoids CAN latency during the match.
     */
    SEED_ON_STARTUP
  }

  /**
   * Copies {@code canCoder} defensively and verifies that the CAN ID and gear ratios are valid.
   *
   * @param canCoder CANcoder configuration
   * @param mode feedback integration mode
   * @param rotorToSensorRatio motor-to-encoder gear ratio
   * @param sensorToMechanismRatio encoder-to-mechanism gear ratio
   * @throws NullPointerException if {@code canCoder} or {@code mode} is {@code null}
   * @throws IllegalArgumentException if {@code canCoder.CanCoderId < 0} or any ratio is
   *     non-positive
   */
  public AbsoluteEncoderConfig {
    Objects.requireNonNull(canCoder, "canCoder");
    Objects.requireNonNull(mode, "mode");
    if (canCoder.CanCoderId < 0) {
      throw new IllegalArgumentException(
          "AbsoluteEncoderConfig requires a non-negative CanCoderId: " + canCoder.CanCoderId);
    }
    if (!Double.isFinite(sensorToMechanismRatio) || sensorToMechanismRatio <= 0.0) {
      throw new IllegalArgumentException(
          "sensorToMechanismRatio must be positive: " + sensorToMechanismRatio);
    }
    if (mode == FeedbackMode.FUSED_CANCODER
        && (!Double.isFinite(rotorToSensorRatio) || rotorToSensorRatio <= 0.0)) {
      throw new IllegalArgumentException(
          "rotorToSensorRatio must be positive for FUSED_CANCODER: " + rotorToSensorRatio);
    }
    canCoder = new CanCoderConfig(canCoder);
  }

  /**
   * Returns a safe copy of the underlying {@link CanCoderConfig} so callers cannot accidentally
   * mutate this immutable record.
   *
   * @return defensive copy of {@link CanCoderConfig}
   */
  @Override
  public CanCoderConfig canCoder() {
    return new CanCoderConfig(canCoder);
  }

  /**
   * Creates a {@link FeedbackMode#FUSED_CANCODER} config (Phoenix Pro): blends the CANcoder's true
   * angle with the motor's fast internal rotor sensor for smooth, drift-free control.
   *
   * @param canCoder CANcoder wiring and magnet zero-offset configuration
   * @param rotorToSensorRatio motor turns per 1 turn of the CANcoder (for example, {@code 40.0} if
   *     a 40:1 gearbox sits between motor and CANcoder)
   * @param sensorToMechanismRatio CANcoder turns per 1 turn of the mechanism (typically {@code 1.0}
   *     when the CANcoder sits right on the arm/wrist pivot shaft)
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig fused(
      CanCoderConfig canCoder, double rotorToSensorRatio, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.FUSED_CANCODER, rotorToSensorRatio, sensorToMechanismRatio);
  }

  /**
   * Creates a {@link FeedbackMode#REMOTE_CANCODER} config that closes the motor's position loop
   * directly on the CANcoder over CAN (no Phoenix Pro required).
   *
   * @param canCoder CANcoder wiring and magnet zero-offset configuration
   * @param sensorToMechanismRatio CANcoder turns per 1 turn of the mechanism ({@code 1.0} if
   *     mounted 1:1 on the pivot shaft)
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig remote(
      CanCoderConfig canCoder, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.REMOTE_CANCODER, 1.0, sensorToMechanismRatio);
  }

  /**
   * Creates a {@link FeedbackMode#SEED_ON_STARTUP} config that reads the CANcoder once at robot
   * boot to initialize the motor's angle, then runs closed-loop control on the motor's built-in
   * rotor encoder.
   *
   * @param canCoder CANcoder wiring and magnet zero-offset configuration
   * @param sensorToMechanismRatio CANcoder turns per 1 turn of the mechanism
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig seedOnStartup(
      CanCoderConfig canCoder, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.SEED_ON_STARTUP, 1.0, sensorToMechanismRatio);
  }
}
