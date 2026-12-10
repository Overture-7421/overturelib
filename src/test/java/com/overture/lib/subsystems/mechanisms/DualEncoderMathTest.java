// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DualEncoderMathTest {
  @Test
  void solvesShelbyV1GearsAcrossFullAsymmetricRange() {
    // v1 turreted Shelby: 100T turret, 28T enc1, 26T enc2, [-219, +207] deg.
    double t = 100.0;
    double n1 = 28.0;
    double n2 = 26.0;
    assertEquals(1310.4, DualEncoderMath.uniqueRangeDegrees(t, n1, n2), 1e-6);

    for (double truthDeg = -219.0; truthDeg <= 207.0; truthDeg += 3.5) {
      double e1 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n1));
      double e2 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n2));
      DualEncoderMath.Solution sol =
          DualEncoderMath.solveTurretAngleDegrees(e1, e2, t, n1, n2, -219.0, 207.0, 15.0);
      assertTrue(sol.valid(), "Expected valid solution at " + truthDeg + " deg");
      assertEquals(truthDeg, sol.angleDegrees(), 1e-6);
      assertEquals(0.0, sol.residualDegrees(), 1e-6);
    }
  }

  @Test
  void solvesKatanaFtcGearsAndNegativeDiscontinuityInputs() {
    // Overture Katana FTC: 176T turret, 28T enc1, 32T enc2, [-180, +180] deg.
    double t = 176.0;
    double n1 = 28.0;
    double n2 = 32.0;
    assertEquals(360.0 * 224.0 / 176.0, DualEncoderMath.uniqueRangeDegrees(t, n1, n2), 1e-6);

    for (double truthDeg = -180.0; truthDeg <= 180.0; truthDeg += 5.0) {
      // Simulate CANcoder configured with 0.5 discontinuity point -> [-180, 180).
      double e1 = DualEncoderMath.wrapDegrees180(truthDeg * (t / n1));
      double e2 = DualEncoderMath.wrapDegrees180(truthDeg * (t / n2));
      DualEncoderMath.Solution sol =
          DualEncoderMath.solveTurretAngleDegrees(e1, e2, t, n1, n2, -180.0, 180.0, 15.0);
      assertTrue(sol.valid(), "Expected valid solution at " + truthDeg + " deg");
      assertEquals(truthDeg, sol.angleDegrees(), 1e-6);
    }
  }

  @Test
  void solvesGeneralCoprimeGearsWhereDifferenceExceedsGcd() {
    // 19T and 23T have |N1-N2| = 4 but gcd = 1 -> true unique range = 437 / 100 * 360 = 1573.2 deg.
    double t = 100.0;
    double n1 = 19.0;
    double n2 = 23.0;
    assertEquals(1573.2, DualEncoderMath.uniqueRangeDegrees(t, n1, n2), 1e-6);

    for (double truthDeg = -360.0; truthDeg <= 360.0; truthDeg += 17.0) {
      double e1 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n1));
      double e2 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n2));
      DualEncoderMath.Solution sol =
          DualEncoderMath.solveTurretAngleDegrees(e1, e2, t, n1, n2, -360.0, 360.0, 10.0);
      assertTrue(sol.valid(), "Expected valid solution at " + truthDeg + " deg");
      assertEquals(truthDeg, sol.angleDegrees(), 1e-6);
    }
  }

  @Test
  void handlesZeroWrapBoundaryNoiseFusionAndSlippedGearFaults() {
    double t = 100.0;
    double n1 = 28.0;
    double n2 = 26.0;

    // Slight negative angle where both encoders sit just below 360 deg.
    double truthDeg = -0.05;
    double e1 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n1));
    double e2 = DualEncoderMath.normalizeDegrees360(truthDeg * (t / n2));
    DualEncoderMath.Solution wrapSol =
        DualEncoderMath.solveTurretAngleDegrees(e1, e2, t, n1, n2, -210.0, 210.0, 15.0);
    assertTrue(wrapSol.valid());
    assertEquals(truthDeg, wrapSol.angleDegrees(), 1e-6);

    // Equal small measurement noise (+1.5 deg on enc1) is reduced by least-squares fusion.
    double noisyDeg = 123.4;
    double e1Noisy = DualEncoderMath.normalizeDegrees360(noisyDeg * (t / n1) + 1.5);
    double e2Clean = DualEncoderMath.normalizeDegrees360(noisyDeg * (t / n2));
    DualEncoderMath.Solution noisySol =
        DualEncoderMath.solveTurretAngleDegrees(e1Noisy, e2Clean, t, n1, n2, -210.0, 210.0, 15.0);
    assertTrue(noisySol.valid());
    assertTrue(Math.abs(noisySol.angleDegrees() - noisyDeg) < 0.25);

    // Slipped gear on encoder 2 by 13.8 deg (half a Vernier spacing on 28/26) exceeds 10 deg gate.
    double e1Slip = DualEncoderMath.normalizeDegrees360(45.0 * (t / n1));
    double e2Slip = DualEncoderMath.normalizeDegrees360(45.0 * (t / n2) + 13.8);
    DualEncoderMath.Solution slipSol =
        DualEncoderMath.solveTurretAngleDegrees(e1Slip, e2Slip, t, n1, n2, -210.0, 210.0, 10.0);
    assertFalse(slipSol.valid());
    assertTrue(Math.abs(slipSol.residualDegrees()) > 10.0);
  }

  @Test
  void rejectsInvalidOrIdenticalGearTeeth() {
    assertThrows(
        IllegalArgumentException.class, () -> DualEncoderMath.uniqueRangeDegrees(100, 28, 28));
    assertThrows(
        IllegalArgumentException.class, () -> DualEncoderMath.uniqueRangeDegrees(0, 28, 26));
  }
}
