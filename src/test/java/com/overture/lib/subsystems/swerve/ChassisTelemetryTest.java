// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class ChassisTelemetryTest {
  @Test
  void evaluateTempFlagHandlesNaNTriggerAndHysteresis() {
    assertFalse(ChassisTelemetry.evaluateTempFlag(Double.NaN, false, 80.0, 75.0));
    assertFalse(ChassisTelemetry.evaluateTempFlag(Double.NaN, true, 80.0, 75.0));
    assertFalse(ChassisTelemetry.evaluateTempFlag(79.9, false, 80.0, 75.0));
    assertTrue(ChassisTelemetry.evaluateTempFlag(80.0, false, 80.0, 75.0));
    assertTrue(ChassisTelemetry.evaluateTempFlag(76.0, true, 80.0, 75.0));
    assertFalse(ChassisTelemetry.evaluateTempFlag(75.0, true, 80.0, 75.0));
  }
}
