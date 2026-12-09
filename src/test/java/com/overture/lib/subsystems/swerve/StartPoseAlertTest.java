// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class StartPoseAlertTest {
  private MockLogSink logSink;

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    Logging.resetSink();
  }

  @Test
  void raisesAlertWhileDisabledOffMarkAndClearsWhenAlignedOrEnabled() {
    Pose2d[] est = {new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(0.0))};
    Pose2d[] expected = {new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(0.0))};
    boolean[] enabled = {false};

    try (StartPoseAlert alert =
        new StartPoseAlert(
            () -> est[0], () -> expected[0], () -> enabled[0], 0.20, Rotation2d.fromDegrees(8.0))) {
      alert.update();
      assertFalse(alert.isMismatchActive());
      assertTrue(alert.isAligned());

      // Position off by 0.35 m -> alert activates.
      est[0] = new Pose2d(2.35, 3.0, Rotation2d.fromDegrees(0.0));
      alert.update();
      assertTrue(alert.isMismatchActive());
      assertEquals(0.35, alert.getPositionErrorMeters(), 1e-6);
      assertTrue(logSink.booleans.get("/Swerve/StartPoseAlert/Mismatch"));

      // Position fixed, heading off by 15 deg -> still mismatching.
      est[0] = new Pose2d(2.05, 3.0, Rotation2d.fromDegrees(15.0));
      alert.update();
      assertTrue(alert.isMismatchActive());
      assertEquals(Math.toRadians(-15.0), alert.getHeadingErrorRadians(), 1e-6);

      // Robot enables -> alert immediately clears.
      enabled[0] = true;
      alert.update();
      assertFalse(alert.isMismatchActive());
      assertFalse(logSink.booleans.get("/Swerve/StartPoseAlert/Mismatch"));

      // Null expected start pose while disabled -> no alert.
      enabled[0] = false;
      expected[0] = null;
      alert.update();
      assertFalse(alert.isMismatchActive());
    }
  }
}
