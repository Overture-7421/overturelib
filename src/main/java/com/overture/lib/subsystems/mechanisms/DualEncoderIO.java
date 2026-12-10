// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Internal hardware seam for reading two geared absolute CANcoders on a Vernier / Chinese Remainder
 * Theorem (CRT) multi-turn turret ({@link TurretMechanism}). Separating hardware reads behind this
 * interface lets desktop unit tests simulate any turret angle, noise, or slipped gear directly.
 */
interface DualEncoderIO extends AutoCloseable {
  /** Reusable snapshot holding both absolute encoder angles and CAN connection flags. */
  final class Inputs {
    /** Encoder 1 absolute angle wrapped to {@code [0, 360)} degrees. */
    public double encoder1Degrees;

    /** Encoder 2 absolute angle wrapped to {@code [0, 360)} degrees. */
    public double encoder2Degrees;

    /** {@code true} while encoder 1 is talking normally on CAN. */
    public boolean encoder1Connected = true;

    /** {@code true} while encoder 2 is talking normally on CAN. */
    public boolean encoder2Connected = true;

    /** Creates a blank dual-encoder snapshot defaulting both sensors to connected. */
    Inputs() {}
  }

  /**
   * Reads both absolute encoders in a single batched CAN call and copies them into {@code inputs}.
   *
   * @param inputs reusable snapshot object to fill in
   */
  void updateInputs(Inputs inputs);

  /** Releases both CANcoder devices and their disconnection alerts. */
  @Override
  void close();
}
