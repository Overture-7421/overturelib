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
 * tests, keeping all unit scaling, cosine conditioning, deadband, and FOC/voltage selection logic
 * testable without Phoenix native libraries.
 */
interface SwerveModuleIO {
  /** Reusable per-loop raw sensor snapshot populated by {@link #readInputs(Inputs)}. */
  final class Inputs {
    /** Latency-compensated drive wheel position, in mechanism rotations. */
    double drivePositionRotations;

    /** Drive wheel velocity, in mechanism rotations per second. */
    double driveVelocityRps;

    /** Latency-compensated module azimuth angle, in rotations. */
    double turnAngleRotations;

    /** Applied drive motor voltage, in volts. */
    double driveVoltageV;

    /**
     * Active closed-loop drive feedforward (amps in torque-current mode, volts in voltage mode).
     */
    double driveFeedForward;

    /** Drive motor torque/stator current, in amps. */
    double driveStatorCurrentA;

    /** Drive motor supply current, in amps. */
    double driveSupplyCurrentA;
  }

  /** Returns Phoenix status signals to include in batched CAN refreshes (empty in tests). */
  BaseStatusSignal[] getInputSignals();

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

  /** Updates driver-station disconnection alerts for this module's devices. */
  void updateConnectionAlerts();
}
