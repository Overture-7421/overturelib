// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.sensors.CanCoderConfig;
import java.util.Objects;

/**
 * Immutable Vernier / Chinese Remainder Theorem (CRT) dual-CANcoder configuration for multi-turn
 * absolute turret positioning (as used on v1 turreted Shelby and Overture Katana).
 *
 * <p>Supply the two {@link CanCoderConfig} descriptors and CAD gear tooth counts; {@link
 * TurretMechanism} automatically solves the absolute turret angle on startup, seeds the motor
 * encoder, and optionally monitors encoder-2 residual every periodic tick to raise a Driver Station
 * alert if a gear slips or a sensor disconnects.
 *
 * @param encoder1 configuration of the primary absolute CANcoder
 * @param encoder2 configuration of the secondary absolute CANcoder
 * @param turretGearTeeth tooth count (or pitch diameter) of the turret ring gear
 * @param encoder1GearTeeth tooth count (or pitch diameter) of encoder 1's meshing gear
 * @param encoder2GearTeeth tooth count (or pitch diameter) of encoder 2's meshing gear
 * @param maxResidualDegrees maximum acceptable encoder-2 disagreement in degrees before flagging a
 *     fault
 * @param maxConsecutiveFaults consecutive faulty reads before declaring dual-encoder unhealthy
 * @param verifyContinuously {@code true} to keep refreshing and checking both CANcoders in {@code
 *     periodic()} after startup seeding
 */
public record DualEncoderConfig(
    CanCoderConfig encoder1,
    CanCoderConfig encoder2,
    double turretGearTeeth,
    double encoder1GearTeeth,
    double encoder2GearTeeth,
    double maxResidualDegrees,
    int maxConsecutiveFaults,
    boolean verifyContinuously) {

  /** Default maximum acceptable encoder-2 disagreement before faulting, in degrees. */
  public static final double kDefaultMaxResidualDegrees = 20.0;

  /** Default consecutive bad reads required before latching a dual-encoder health alert. */
  public static final int kDefaultMaxConsecutiveFaults = 5;

  /**
   * Validates encoder IDs, distinct positive gear tooth counts, and fault thresholds, and
   * defensively copies both {@link CanCoderConfig} objects.
   *
   * @throws NullPointerException if {@code encoder1} or {@code encoder2} is {@code null}
   * @throws IllegalArgumentException if any ID, gear tooth count, or threshold is invalid
   */
  public DualEncoderConfig {
    Objects.requireNonNull(encoder1, "encoder1");
    Objects.requireNonNull(encoder2, "encoder2");
    if (encoder1.CanCoderId < 0 || encoder2.CanCoderId < 0) {
      throw new IllegalArgumentException(
          "DualEncoderConfig requires non-negative CANcoder IDs: "
              + encoder1.CanCoderId
              + ", "
              + encoder2.CanCoderId);
    }
    DualEncoderMath.uniqueRangeDegrees(turretGearTeeth, encoder1GearTeeth, encoder2GearTeeth);
    if (!Double.isFinite(maxResidualDegrees) || maxResidualDegrees <= 0.0) {
      throw new IllegalArgumentException(
          "maxResidualDegrees must be positive: " + maxResidualDegrees);
    }
    if (maxConsecutiveFaults < 1) {
      throw new IllegalArgumentException(
          "maxConsecutiveFaults must be >= 1: " + maxConsecutiveFaults);
    }
    encoder1 = new CanCoderConfig(encoder1);
    encoder2 = new CanCoderConfig(encoder2);
  }

  /**
   * Returns a defensive copy of encoder 1's {@link CanCoderConfig}.
   *
   * @return defensive copy of encoder 1 config
   */
  @Override
  public CanCoderConfig encoder1() {
    return new CanCoderConfig(encoder1);
  }

  /**
   * Returns a defensive copy of encoder 2's {@link CanCoderConfig}.
   *
   * @return defensive copy of encoder 2 config
   */
  @Override
  public CanCoderConfig encoder2() {
    return new CanCoderConfig(encoder2);
  }

  /**
   * Creates a {@code DualEncoderConfig} with standard residual ({@value
   * #kDefaultMaxResidualDegrees} deg), fault count ({@value #kDefaultMaxConsecutiveFaults}), and
   * continuous verification enabled.
   *
   * @param encoder1 configuration of the primary absolute CANcoder
   * @param encoder2 configuration of the secondary absolute CANcoder
   * @param turretGearTeeth tooth count of the turret ring gear
   * @param encoder1GearTeeth tooth count of encoder 1's gear
   * @param encoder2GearTeeth tooth count of encoder 2's gear
   * @return immutable {@code DualEncoderConfig}
   */
  public static DualEncoderConfig of(
      CanCoderConfig encoder1,
      CanCoderConfig encoder2,
      double turretGearTeeth,
      double encoder1GearTeeth,
      double encoder2GearTeeth) {
    return new DualEncoderConfig(
        encoder1,
        encoder2,
        turretGearTeeth,
        encoder1GearTeeth,
        encoder2GearTeeth,
        kDefaultMaxResidualDegrees,
        kDefaultMaxConsecutiveFaults,
        true);
  }

  /**
   * Returns a copy with a custom maximum encoder-2 residual threshold in degrees.
   *
   * @param residualDegrees maximum acceptable residual in degrees
   * @return updated {@code DualEncoderConfig}
   */
  public DualEncoderConfig withMaxResidualDegrees(double residualDegrees) {
    return new DualEncoderConfig(
        encoder1,
        encoder2,
        turretGearTeeth,
        encoder1GearTeeth,
        encoder2GearTeeth,
        residualDegrees,
        maxConsecutiveFaults,
        verifyContinuously);
  }

  /**
   * Returns a copy with a custom consecutive-fault count threshold.
   *
   * @param count consecutive faulty reads before flagging unhealthy
   * @return updated {@code DualEncoderConfig}
   */
  public DualEncoderConfig withMaxConsecutiveFaults(int count) {
    return new DualEncoderConfig(
        encoder1,
        encoder2,
        turretGearTeeth,
        encoder1GearTeeth,
        encoder2GearTeeth,
        maxResidualDegrees,
        count,
        verifyContinuously);
  }

  /**
   * Returns a copy toggling continuous periodic dual-encoder verification.
   *
   * @param verify {@code true} to refresh and monitor both encoders every periodic tick
   * @return updated {@code DualEncoderConfig}
   */
  public DualEncoderConfig withVerifyContinuously(boolean verify) {
    return new DualEncoderConfig(
        encoder1,
        encoder2,
        turretGearTeeth,
        encoder1GearTeeth,
        encoder2GearTeeth,
        maxResidualDegrees,
        maxConsecutiveFaults,
        verify);
  }

  /**
   * Returns the total unambiguous turret travel range provided by these gear tooth counts, in
   * degrees.
   *
   * @return unique unambiguous angular span in degrees
   */
  public double uniqueRangeDegrees() {
    return DualEncoderMath.uniqueRangeDegrees(
        turretGearTeeth, encoder1GearTeeth, encoder2GearTeeth);
  }
}
