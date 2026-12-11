// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;

class SupplyCurrentPolicyTest {
  @Test
  void dividesTotalAcrossMotorsClampsBoundsAndSuppressesDeadbandNoise() {
    SupplyCurrentPolicy policy = new SupplyCurrentPolicy(4, 15.0, 50.0, 50.0);
    assertEquals(4, policy.getMotorCount());
    assertEquals(60.0, policy.getMinTotalAmps(), 1e-6);
    assertEquals(200.0, policy.getMaxTotalAmps(), 1e-6);

    // 192 A / 4 = 48 A/motor -> delta 2 A < 2.5 A deadband -> suppressed.
    assertTrue(policy.evaluateTotalAllowanceAmps(192.0).isEmpty());
    assertEquals(50.0, policy.getLastAppliedPerMotorAmps(), 1e-6);

    // 120 A / 4 = 30 A/motor -> emits 30 A/motor.
    OptionalDouble first = policy.evaluateTotalAllowanceAmps(120.0);
    assertTrue(first.isPresent());
    assertEquals(30.0, first.getAsDouble(), 1e-6);
    assertEquals(30.0, policy.getLastAppliedPerMotorAmps(), 1e-6);

    // Non-finite and within-deadband adjustments ignored.
    assertTrue(policy.evaluateTotalAllowanceAmps(Double.NaN).isEmpty());
    assertTrue(policy.evaluateTotalAllowanceAmps(124.0).isEmpty());

    // Below floor clamps to 15 A/motor; updating floor raises minTotalAmps.
    OptionalDouble floor = policy.evaluateTotalAllowanceAmps(20.0);
    assertTrue(floor.isPresent());
    assertEquals(15.0, floor.getAsDouble(), 1e-6);

    policy.setMinPerMotorAmps(22.0);
    assertEquals(88.0, policy.getMinTotalAmps(), 1e-6);
    OptionalDouble raised = policy.evaluateTotalAllowanceAmps(20.0);
    assertTrue(raised.isPresent());
    assertEquals(22.0, raised.getAsDouble(), 1e-6);
  }

  @Test
  void emitsExactFloorAndNominalEndpointsEvenInsideDeadbandAndHandlesRounding() {
    SupplyCurrentPolicy policy = new SupplyCurrentPolicy(1, 15.0, 40.0, 40.0, 2.5);
    // Drop to 37.5 (exact 2.5 A step) -> emitted.
    assertEquals(37.5, policy.evaluateTotalAllowanceAmps(37.5).orElseThrow(), 1e-6);
    // Drop by 0.2 to 37.3 -> suppressed.
    assertTrue(policy.evaluateTotalAllowanceAmps(37.3).isEmpty());
    // Step down to 35.0 (exact 2.5 A from 37.5) -> emitted.
    assertEquals(35.0, policy.evaluateTotalAllowanceAmps(35.0).orElseThrow(), 1e-6);
    // Step to 38.0 (+3.0 A) -> emitted.
    assertEquals(38.0, policy.evaluateTotalAllowanceAmps(38.0).orElseThrow(), 1e-6);
    // Recover to exact nominal ceiling 40.0 (+2.0 A < 2.5 A deadband) -> endpoint MUST emit!
    assertEquals(40.0, policy.evaluateTotalAllowanceAmps(40.0).orElseThrow(), 1e-6);
    // Repeating 40.0 -> suppressed (no duplicate endpoint write).
    assertTrue(policy.evaluateTotalAllowanceAmps(40.0).isEmpty());

    // Drop to 16.5, then to exact floor 15.0 (-1.5 A < 2.5 A) -> floor endpoint MUST emit!
    assertEquals(16.5, policy.evaluateTotalAllowanceAmps(16.5).orElseThrow(), 1e-6);
    assertEquals(15.0, policy.evaluateTotalAllowanceAmps(15.0).orElseThrow(), 1e-6);
    assertTrue(policy.evaluateTotalAllowanceAmps(15.0).isEmpty());
  }

  @Test
  void rejectsNonPositiveMotorCount() {
    assertThrows(
        IllegalArgumentException.class, () -> new SupplyCurrentPolicy(0, 10.0, 40.0, 40.0));
  }
}
