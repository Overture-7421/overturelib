// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/** Deterministic in-memory {@link DualEncoderIO} fake for CRT turret unit tests. */
final class InMemoryDualEncoderIO implements DualEncoderIO {
  double encoder1Degrees = 0.0;
  double encoder2Degrees = 0.0;
  boolean encoder1Connected = true;
  boolean encoder2Connected = true;
  boolean closed = false;

  /** Populates both simulated encoders from a known physical turret angle and tooth counts. */
  void setTrueTurretAngleDegrees(
      double trueAngleDegrees,
      double turretGearTeeth,
      double encoder1GearTeeth,
      double encoder2GearTeeth) {
    encoder1Degrees =
        DualEncoderMath.normalizeDegrees360(
            trueAngleDegrees * (turretGearTeeth / encoder1GearTeeth));
    encoder2Degrees =
        DualEncoderMath.normalizeDegrees360(
            trueAngleDegrees * (turretGearTeeth / encoder2GearTeeth));
  }

  @Override
  public void updateInputs(Inputs inputs) {
    inputs.encoder1Degrees = encoder1Degrees;
    inputs.encoder2Degrees = encoder2Degrees;
    inputs.encoder1Connected = encoder1Connected;
    inputs.encoder2Connected = encoder2Connected;
  }

  @Override
  public void close() {
    closed = true;
  }
}
