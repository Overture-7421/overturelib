// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class MechanismMathTest {
  @Test
  void computesRotorRotationsPerMeterForContinuousAndCascadeElevators() {
    double continuous = MechanismMath.rotorRotationsPerMeter(10.0, 0.025, 1.0);
    assertEquals(10.0 / (2.0 * Math.PI * 0.025), continuous, 1e-9);

    double cascade2Stage = MechanismMath.rotorRotationsPerMeter(10.0, 0.025, 2.0);
    assertEquals(continuous / 2.0, cascade2Stage, 1e-9);

    assertThrows(
        IllegalArgumentException.class,
        () -> MechanismMath.rotorRotationsPerMeter(0.0, 0.025, 1.0));
  }

  @Test
  void normalizesForwardAndReversedEndpoints() {
    assertEquals(0.5, MechanismMath.normalizedFraction(0.75, 0.0, 1.5), 1e-9);
    // Reversed intake pivot: 80 deg stowed -> 0.0, 4 deg deployed -> 1.0.
    assertEquals(0.0, MechanismMath.normalizedFraction(80.0, 80.0, 4.0), 1e-9);
    assertEquals(1.0, MechanismMath.normalizedFraction(4.0, 80.0, 4.0), 1e-9);
    assertEquals(0.5, MechanismMath.normalizedFraction(42.0, 80.0, 4.0), 1e-9);
    assertEquals(0.0, MechanismMath.normalizedFraction(95.0, 80.0, 4.0), 1e-9);
  }

  @Test
  void convertsFlywheelSurfaceSpeedAndDetectsHomingAndStall() {
    double rps = MechanismMath.surfaceSpeedMpsToRps(10.0, 0.0508);
    assertEquals(10.0, MechanismMath.rpsToSurfaceSpeedMps(rps, 0.0508), 1e-9);

    assertTrue(MechanismMath.isHomingContactDetected(0.01, 25.0, 0.02, 20.0));
    assertFalse(MechanismMath.isHomingContactDetected(0.01, 10.0, 0.02, 20.0));
    assertTrue(MechanismMath.isHomingContactDetected(0.01, 0.0, 0.02, 0.0));

    assertTrue(MechanismMath.isRollerStalled(2.0, 30.0, 5.0, 25.0));
    assertFalse(MechanismMath.isRollerStalled(15.0, 30.0, 5.0, 25.0));
    assertTrue(MechanismMath.isRollerStalled(15.0, 30.0, Double.POSITIVE_INFINITY, 25.0));
  }
}
