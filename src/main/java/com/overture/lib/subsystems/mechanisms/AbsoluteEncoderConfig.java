// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.sensors.CanCoderConfig;
import java.util.Objects;

/**
 * Immutable single-CANcoder feedback configuration for an arm, wrist, pivot, hood, elevator, or
 * turret mechanism.
 *
 * @param canCoder CANcoder ID, magnet offset, direction, and discontinuity point
 * @param mode how the CANcoder integrates with the TalonFX feedback loop
 * @param rotorToSensorRatio motor rotor rotations per CANcoder shaft rotation (used for {@link
 *     FeedbackMode#FUSED_CANCODER})
 * @param sensorToMechanismRatio CANcoder shaft rotations per mechanism output rotation
 */
public record AbsoluteEncoderConfig(
    CanCoderConfig canCoder,
    FeedbackMode mode,
    double rotorToSensorRatio,
    double sensorToMechanismRatio) {

  /** Selects how a single {@link com.overture.lib.sensors.OverCANCoder} couples to the leader. */
  public enum FeedbackMode {
    /** Phoenix Pro {@code FusedCANcoder} combining rotor speed with absolute CANcoder position. */
    FUSED_CANCODER,

    /** {@code RemoteCANcoder} closing position directly on the CANcoder signal. */
    REMOTE_CANCODER,

    /** Reads the CANcoder once at startup to seed the TalonFX internal rotor sensor. */
    SEED_ON_STARTUP
  }

  /**
   * Defensively copies {@code canCoder} and validates positive gear ratios.
   *
   * @throws NullPointerException if {@code canCoder} or {@code mode} is {@code null}
   * @throws IllegalArgumentException if {@code canCoder.CanCoderId < 0} or ratios are invalid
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
   * Returns a defensive copy of the underlying {@link CanCoderConfig}.
   *
   * @return defensive copy of {@link CanCoderConfig}
   */
  @Override
  public CanCoderConfig canCoder() {
    return new CanCoderConfig(canCoder);
  }

  /**
   * Creates a {@link FeedbackMode#FUSED_CANCODER} configuration.
   *
   * @param canCoder CANcoder wiring and magnet offset configuration
   * @param rotorToSensorRatio motor rotor rotations per CANcoder shaft rotation
   * @param sensorToMechanismRatio CANcoder shaft rotations per mechanism output rotation (typically
   *     {@code 1.0} when mounted directly on the pivot shaft)
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig fused(
      CanCoderConfig canCoder, double rotorToSensorRatio, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.FUSED_CANCODER, rotorToSensorRatio, sensorToMechanismRatio);
  }

  /**
   * Creates a {@link FeedbackMode#REMOTE_CANCODER} configuration.
   *
   * @param canCoder CANcoder wiring and magnet offset configuration
   * @param sensorToMechanismRatio CANcoder shaft rotations per mechanism output rotation
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig remote(
      CanCoderConfig canCoder, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.REMOTE_CANCODER, 1.0, sensorToMechanismRatio);
  }

  /**
   * Creates a {@link FeedbackMode#SEED_ON_STARTUP} configuration that reads the CANcoder on boot to
   * initialize the TalonFX rotor sensor and then runs closed-loop on the rotor encoder.
   *
   * @param canCoder CANcoder wiring and magnet offset configuration
   * @param sensorToMechanismRatio CANcoder shaft rotations per mechanism output rotation
   * @return immutable {@code AbsoluteEncoderConfig}
   */
  public static AbsoluteEncoderConfig seedOnStartup(
      CanCoderConfig canCoder, double sensorToMechanismRatio) {
    return new AbsoluteEncoderConfig(
        canCoder, FeedbackMode.SEED_ON_STARTUP, 1.0, sensorToMechanismRatio);
  }
}
