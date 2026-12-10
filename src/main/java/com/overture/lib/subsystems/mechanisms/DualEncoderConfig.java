// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.sensors.CanCoderConfig;
import java.util.Objects;

/**
 * Configuration for reading a turret's exact multi-turn absolute angle from two absolute CANcoders
 * mounted on differently sized gears -- called <em>Vernier gearing</em> or <em>Chinese Remainder
 * Theorem (CRT)</em> sensing (used on v1 turreted Shelby and Overture Katana).
 *
 * <p>Because the two encoder gears have different tooth counts, their readings drift apart at a
 * known rate as the turret spins, letting {@link TurretMechanism} determine the turret's exact
 * unwrapped angle on power-up (even if the turret was left twisted past +/-180 deg) without ever
 * needing manual zeroing. It also continuously checks the <em>residual</em> (how much encoder 2
 * disagrees with encoder 1) and raises a Driver Station alert if a gear skips teeth or a sensor
 * unplugs.
 *
 * @param encoder1 wiring and magnet offset of the first absolute CANcoder
 * @param encoder2 wiring and magnet offset of the second absolute CANcoder
 * @param turretGearTeeth tooth count (or pitch diameter) of the main turret ring gear
 * @param encoder1GearTeeth tooth count (or pitch diameter) of encoder 1's meshing gear
 * @param encoder2GearTeeth tooth count (or pitch diameter) of encoder 2's meshing gear (must differ
 *     from {@code encoder1GearTeeth})
 * @param maxResidualDegrees largest allowed disagreement (<em>residual</em>) between encoder 2 and
 *     the angle predicted from encoder 1, in degrees, before flagging a gear-slip/offset fault
 * @param maxConsecutiveFaults how many bad reads in a row must occur before latching the unhealthy
 *     alert (prevents a single noisy CAN glitch from triggering a false alarm)
 * @param verifyContinuously {@code true} to keep reading both CANcoders every 20 ms tick after
 *     startup so slipped gears are caught live during a match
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

  /** Default maximum allowed encoder-2 disagreement (residual) before faulting, in degrees. */
  public static final double kDefaultMaxResidualDegrees = 20.0;

  /** Default number of consecutive bad reads before raising a dual-encoder health alert. */
  public static final int kDefaultMaxConsecutiveFaults = 5;

  /**
   * Validates that both CANcoder IDs are non-negative, gear tooth counts are positive and distinct,
   * and fault thresholds are sensible, while defensively copying both CANcoder configs.
   *
   * @param encoder1 first CANcoder configuration
   * @param encoder2 second CANcoder configuration
   * @param turretGearTeeth main turret gear tooth count
   * @param encoder1GearTeeth encoder 1 gear tooth count
   * @param encoder2GearTeeth encoder 2 gear tooth count
   * @param maxResidualDegrees maximum allowed CRT residual, in degrees
   * @param maxConsecutiveFaults consecutive bad reads before faulting
   * @param verifyContinuously whether to cross-check continuously during periodic ticks
   * @throws NullPointerException if {@code encoder1} or {@code encoder2} is {@code null}
   * @throws IllegalArgumentException if any ID, gear tooth count, or fault threshold is invalid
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
   * Returns a safe copy of encoder 1's {@link CanCoderConfig}.
   *
   * @return defensive copy of encoder 1's configuration
   */
  @Override
  public CanCoderConfig encoder1() {
    return new CanCoderConfig(encoder1);
  }

  /**
   * Returns a safe copy of encoder 2's {@link CanCoderConfig}.
   *
   * @return defensive copy of encoder 2's configuration
   */
  @Override
  public CanCoderConfig encoder2() {
    return new CanCoderConfig(encoder2);
  }

  /**
   * Creates a {@code DualEncoderConfig} with battle-tested defaults ({@value
   * #kDefaultMaxResidualDegrees} deg maximum residual, {@value #kDefaultMaxConsecutiveFaults}
   * consecutive bad reads before alerting, and continuous health checking turned on).
   *
   * @param encoder1 configuration of the first absolute CANcoder
   * @param encoder2 configuration of the second absolute CANcoder
   * @param turretGearTeeth tooth count of the main turret ring gear (for example, {@code 100.0})
   * @param encoder1GearTeeth tooth count of encoder 1's gear (for example, {@code 28.0})
   * @param encoder2GearTeeth tooth count of encoder 2's gear (for example, {@code 26.0})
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
   * Returns a copy with a custom maximum encoder-2 <em>residual</em> (disagreement) limit in
   * degrees. Lower this if your gears have very tight backlash and you want faster slipped-gear
   * warnings; raise it slightly if gear play causes false warnings.
   *
   * @param residualDegrees maximum acceptable disagreement between encoders, in degrees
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
   * Returns a copy changing how many consecutive faulty reads are needed before declaring the
   * dual-encoder pair unhealthy. Higher values ignore brief glitches; lower values alert faster.
   *
   * @param count number of consecutive bad reads before flagging unhealthy (at least 1)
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
   * Returns a copy enabling or disabling continuous periodic health checks after startup seeding.
   * Keep {@code true} (default) to catch slipped gears during matches; set {@code false} to only
   * read the two CANcoders on boot (or when {@link TurretMechanism#reseedFromEncoders()} is
   * called).
   *
   * @param verify {@code true} to check both CANcoders every periodic tick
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
   * Returns the total unique turret rotation range (in degrees) this gear pair can tell apart
   * before repeating. Must be at least as large as the turret's total travel span ({@code
   * maxAngleDeg - minAngleDeg}).
   *
   * @return unique unambiguous angular span in degrees
   */
  public double uniqueRangeDegrees() {
    return DualEncoderMath.uniqueRangeDegrees(
        turretGearTeeth, encoder1GearTeeth, encoder2GearTeeth);
  }
}
