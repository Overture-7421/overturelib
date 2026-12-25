// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class MechanismCurrentLimiterTest {
  @Test
  void splitsTotalLimitAcrossMotorsClampsLowerLimitAndAppliesDeadband() {
    CurrentLimitsConfigs base =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(80.0)
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(50.0)
            .withSupplyCurrentLowerLimit(35.0)
            .withSupplyCurrentLowerTime(0.5);
    List<CurrentLimitsConfigs> applied = new ArrayList<>();
    MechanismCurrentLimiter limiter =
        new MechanismCurrentLimiter(base, 15.0, 50.0, 2, applied::add, Runnable::run);

    // Within 2.5 A deadband of initial 50 A/motor -> suppressed.
    limiter.applyTotalLimitAmps(96.0);
    assertTrue(applied.isEmpty());

    // 60 A total across 2 motors -> 30 A/motor, lower limit clamped from 35 A down to 30 A.
    limiter.applyTotalLimitAmps(60.0);
    assertEquals(1, applied.size());
    assertEquals(30.0, applied.get(0).SupplyCurrentLimit, 1e-6);
    assertEquals(30.0, applied.get(0).SupplyCurrentLowerLimit, 1e-6);
    assertEquals(80.0, applied.get(0).StatorCurrentLimit, 1e-6);
    assertEquals(0.5, applied.get(0).SupplyCurrentLowerTime, 1e-6);
    assertEquals(30.0, limiter.getLastAppliedPerMotorAmps(), 1e-6);

    // Non-finite input and tiny delta ignored; floor clamp respected.
    limiter.applyTotalLimitAmps(Double.NaN);
    limiter.applyTotalLimitAmps(62.0);
    assertEquals(1, applied.size());

    limiter.applyTotalLimitAmps(10.0);
    assertEquals(2, applied.size());
    assertEquals(15.0, applied.get(1).SupplyCurrentLimit, 1e-6);
  }

  @Test
  void rejectsZeroMotors() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new MechanismCurrentLimiter(new CurrentLimitsConfigs(), 10.0, 40.0));
  }
}
