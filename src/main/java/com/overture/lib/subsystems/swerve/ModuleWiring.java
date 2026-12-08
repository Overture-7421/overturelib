// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.signals.InvertedValue;
import java.util.Objects;

/**
 * Immutable per-module physical wiring identity for one corner of a swerve drivetrain: display
 * name, CAN IDs, absolute encoder zero offset, and motor inversions.
 *
 * <p>Shared drivetrain facts (gear ratios, wheel diameter, CAN bus, current limits, FOC flags, and
 * PID gains) live once on {@link SwerveChassisConfig.Builder} and are resolved into immutable
 * per-module configs at {@code build()} time with no silent overwrites.
 *
 * @param name human-readable module label used in telemetry and alerts (e.g. {@code "Front Left"})
 * @param driveMotorId CAN ID of the drive TalonFX
 * @param turnMotorId CAN ID of the azimuth TalonFX
 * @param canCoderId CAN ID of the fused CANcoder
 * @param encoderOffsetRotations absolute CANcoder magnet offset in rotations
 * @param driveInverted drive motor positive direction
 * @param turnInverted turn motor positive direction
 */
public record ModuleWiring(
    String name,
    int driveMotorId,
    int turnMotorId,
    int canCoderId,
    double encoderOffsetRotations,
    InvertedValue driveInverted,
    InvertedValue turnInverted) {
  /**
   * Validates that the module name and motor inversion values are non-null. Use this 7-argument
   * constructor in {@link SwerveChassisConfig.Builder#modules} when one or both motors on a corner
   * need clockwise-positive inversion.
   *
   * @param name human-readable module label used in telemetry and alerts (e.g. {@code "Front
   *     Left"})
   * @param driveMotorId CAN ID of the drive TalonFX
   * @param turnMotorId CAN ID of the azimuth TalonFX
   * @param canCoderId CAN ID of the fused CANcoder
   * @param encoderOffsetRotations absolute CANcoder magnet offset in rotations
   * @param driveInverted drive motor positive direction
   * @param turnInverted turn motor positive direction
   */
  public ModuleWiring {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(driveInverted, "driveInverted");
    Objects.requireNonNull(turnInverted, "turnInverted");
  }

  /**
   * Creates module wiring with both drive and turn motors set to {@link
   * InvertedValue#CounterClockwise_Positive}. Use this 5-argument constructor in {@code Chassis}
   * setup when your swerve modules use standard counter-clockwise positive polarity.
   *
   * @param name human-readable module label used in telemetry and alerts (e.g. {@code "Front
   *     Left"})
   * @param driveMotorId CAN ID of the drive TalonFX
   * @param turnMotorId CAN ID of the azimuth TalonFX
   * @param canCoderId CAN ID of the fused CANcoder
   * @param encoderOffsetRotations absolute CANcoder magnet offset in rotations
   */
  public ModuleWiring(
      String name,
      int driveMotorId,
      int turnMotorId,
      int canCoderId,
      double encoderOffsetRotations) {
    this(
        name,
        driveMotorId,
        turnMotorId,
        canCoderId,
        encoderOffsetRotations,
        InvertedValue.CounterClockwise_Positive,
        InvertedValue.CounterClockwise_Positive);
  }
}
