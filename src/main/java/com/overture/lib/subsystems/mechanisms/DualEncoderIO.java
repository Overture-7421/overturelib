// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Package-private hardware seam for dual absolute CANcoders used by Vernier / CRT multi-turn
 * turrets in {@link TurretMechanism}.
 */
interface DualEncoderIO extends AutoCloseable {
  /** Mutable per-loop snapshot of both absolute encoder readings and connection health. */
  final class Inputs {
    /** Encoder 1 absolute position in degrees (normalized by {@link DualEncoderMath}). */
    public double encoder1Degrees;

    /** Encoder 2 absolute position in degrees (normalized by {@link DualEncoderMath}). */
    public double encoder2Degrees;

    /** Whether encoder 1 is responding on CAN. */
    public boolean encoder1Connected = true;

    /** Whether encoder 2 is responding on CAN. */
    public boolean encoder2Connected = true;

    /** Creates an empty dual-encoder inputs snapshot. */
    Inputs() {}
  }

  /**
   * Refreshes both absolute encoders in a single batched CAN read and populates {@code inputs}.
   *
   * @param inputs reusable snapshot object to populate
   */
  void updateInputs(Inputs inputs);

  /** Releases any hardware resources or alerts owned by this dual-encoder IO. */
  @Override
  void close();
}
