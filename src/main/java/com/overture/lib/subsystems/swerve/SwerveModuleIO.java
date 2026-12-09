// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;

/**
 * Package-private hardware seam between {@link SwerveModule} and its physical drive motor, turn
 * motor, and absolute encoder.
 *
 * <p>Satisfied by {@link PhoenixSwerveModuleIO} on robots and by an in-memory adapter in JUnit
 * tests, keeping wheel scaling, conditioning, deadband, standstill 0 V brake, and FOC/voltage
 * dispatch testable without Phoenix native libraries.
 */
interface SwerveModuleIO {
  /** Reusable per-loop raw sensor snapshot populated by {@link #readInputs(Inputs)}. */
  final class Inputs {
    double drivePositionRotations;
    double driveVelocityRps;
    double turnAngleRotations;
    double turnVelocityRps;
    double driveVoltageV;
    double turnVoltageV;
    double driveFeedForward;
    double driveStatorCurrentA;
    double driveSupplyCurrentA;
    double driveTempC = Double.NaN;
    double turnTempC = Double.NaN;
  }

  /** Returns Phoenix status signals to include in batched CAN refreshes (empty in tests). */
  BaseStatusSignal[] getInputSignals();

  /** Returns high-rate odometry-only Phoenix status signals (empty in tests). */
  default BaseStatusSignal[] getOdometrySignals() {
    return new BaseStatusSignal[0];
  }

  /**
   * Reads cached raw drive wheel rotations, steer azimuth rotations, and optional drive/turn
   * velocities for high-rate odometry.
   *
   * @param out array receiving {@code [drivePositionRotations, turnAngleRotations]} and, when
   *     {@code out.length >= 4}, {@code [driveVelocityRps, turnVelocityRps]}
   */
  default void readOdometryRotations(double[] out) {
    Inputs tmp = new Inputs();
    readInputs(tmp);
    out[0] = tmp.drivePositionRotations;
    out[1] = tmp.turnAngleRotations;
    if (out.length >= 4) {
      out[2] = tmp.driveVelocityRps;
      out[3] = tmp.turnVelocityRps;
    }
  }

  /** Returns average latency of this module's odometry signals in seconds (0 in tests). */
  default double getOdometryLatencySeconds() {
    return 0.0;
  }

  /** Reads the latest cached hardware signals into {@code out}. */
  void readInputs(Inputs out);

  /** Commands zero volts to the azimuth motor while sitting inside the turn deadband. */
  void setTurnZeroVolts();

  /** Commands closed-loop azimuth position (rotations) and velocity feedforward (rps). */
  void setTurnPosition(double targetRotations, double velocityRps, boolean enableFoc);

  /** Commands passive 0 V neutral brake on the drive motor when idle at standstill. */
  void setDriveIdleBrake();

  /** Commands 1000 Hz closed-loop torque-current velocity control on Slot 1. */
  void setDriveVelocityTorqueCurrent(double wheelRps, double feedForwardAmps);

  /** Commands closed-loop voltage velocity control on Slot 0. */
  void setDriveVelocityVoltage(
      double wheelRps,
      double wheelAccelRps2,
      double feedForwardVolts,
      boolean enableFoc,
      boolean brakeOverride);

  /** Commands open-loop drive voltage (used for SysId characterization). */
  void setDriveVoltage(double volts, boolean enableFoc);

  /** Commands open-loop steer voltage with drive at idle brake (used for steer SysId). */
  default void setTurnVoltage(double volts, boolean enableFoc) {}

  /**
   * Applies Coast ({@code true}) or Brake ({@code false}) neutral mode to drive and turn motors.
   */
  default void setNeutralCoast(boolean coast) {}

  /** Dynamically updates this module's drive motor hardware supply-current limit, in amps. */
  default void setDriveSupplyCurrentLimit(double amps) {}

  /** Updates driver-station disconnection alerts for this module's devices. */
  void updateConnectionAlerts();
}
