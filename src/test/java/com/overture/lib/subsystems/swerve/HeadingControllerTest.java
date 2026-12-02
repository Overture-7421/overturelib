// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class HeadingControllerTest {
  @Test
  void wrapsAcrossPiBoundaryShortestPath() {
    HeadingController ctrl = new HeadingController(6.0, 0.0, 9.0, 0.01);
    double out = ctrl.calculate(Rotation2d.fromDegrees(175), 0.0, Rotation2d.fromDegrees(-175));
    // Shortest turn from +175 to -175 is +10 degrees (CCW positive)
    assertTrue(out > 0.0, "Expected positive CCW omega across +/-180 deg, got " + out);
  }

  @Test
  void zeroesInsideToleranceWhenStationaryTarget() {
    HeadingController ctrl = new HeadingController(6.0, 0.4, 9.0, Math.toRadians(1.0));
    double out = ctrl.calculate(Rotation2d.fromDegrees(0.4), 0.0, Rotation2d.fromDegrees(0.0), 0.0);
    assertEquals(0.0, out, 1e-9);
  }

  @Test
  void preservesTargetOmegaFeedforwardWhenTrackingMovingTarget() {
    HeadingController ctrl = new HeadingController(6.0, 0.4, 9.0, Math.toRadians(1.0));
    double out = ctrl.calculate(Rotation2d.kZero, 1.5, Rotation2d.kZero, 1.5);
    assertEquals(1.5, out, 1e-6);
  }
}
