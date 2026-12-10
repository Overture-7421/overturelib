// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class TurretMathTest {
  @Test
  void limitedOverlapTurretPreventsWrapChatterWithHysteresis() {
    // 420-degree turret [-205, +205] deg with 12 deg hysteresis.
    // Currently at +195 deg; desired = -165 deg (equivalent to +195 deg) -> stay at +195.
    TurretMath.WrapResult stay =
        TurretMath.chooseWrappedSetpoint(-165.0, 195.0, -205.0, 205.0, 12.0, false);
    assertTrue(stay.reachable());
    assertFalse(stay.wrappedBranch());
    assertEquals(195.0, stay.setpointDegrees(), 1e-6);

    // Desired moves to -150 deg (equivalent +210 deg exceeds +205 limit) -> must wrap to -150 deg.
    TurretMath.WrapResult wrap =
        TurretMath.chooseWrappedSetpoint(-150.0, 195.0, -205.0, 205.0, 12.0, false);
    assertTrue(wrap.reachable());
    assertTrue(wrap.wrappedBranch());
    assertEquals(-150.0, wrap.setpointDegrees(), 1e-6);
  }

  @Test
  void handlesAsymmetricLimitsAndDeadZoneReachability() {
    // Shelby v1 asymmetric limits [-219, +207]: desired +160 deg while at -200 -> stays at -200.
    TurretMath.WrapResult asym =
        TurretMath.chooseWrappedSetpoint(160.0, -200.0, -219.0, 207.0, 12.0, false);
    assertTrue(asym.reachable());
    assertEquals(-200.0, asym.setpointDegrees(), 1e-6);

    // Less-than-360-deg turret [-120, +120]: desired +170 deg is in dead zone -> clamps to +120.
    TurretMath.WrapResult deadZone =
        TurretMath.chooseWrappedSetpoint(170.0, 0.0, -120.0, 120.0, 10.0, false);
    assertFalse(deadZone.reachable());
    assertEquals(120.0, deadZone.setpointDegrees(), 1e-6);

    // Desired -160 deg is closer to -120 stop than +120 stop.
    TurretMath.WrapResult deadZoneNeg =
        TurretMath.chooseWrappedSetpoint(-160.0, 80.0, -120.0, 120.0, 10.0, false);
    assertFalse(deadZoneNeg.reachable());
    assertEquals(-120.0, deadZoneNeg.setpointDegrees(), 1e-6);
  }

  @Test
  void continuousTurretAlwaysTakesShortestPathAcross180() {
    // Currently wound to +530 deg (+170 mod 360), desired -170 deg -> shortest move is +20 -> +550.
    TurretMath.WrapResult res =
        TurretMath.chooseWrappedSetpoint(-170.0, 530.0, -180.0, 180.0, 12.0, true);
    assertTrue(res.reachable());
    assertFalse(res.wrappedBranch());
    assertEquals(550.0, res.setpointDegrees(), 1e-6);
  }

  @Test
  void breaksExact180DegreeTieTowardCenter() {
    // On [-205, +205], currently at +180 deg, desired 0 deg has only 0 deg.
    // Currently at +10 deg, desired -170 deg -> candidates -170 (dist 180) and +190 (dist 180).
    // Center is 0 deg, so -170 (dist 170 from 0) beats +190 (dist 190 from 0).
    TurretMath.WrapResult tie =
        TurretMath.chooseWrappedSetpoint(-170.0, 10.0, -205.0, 205.0, 0.0, false);
    assertTrue(tie.reachable());
    assertEquals(-170.0, tie.setpointDegrees(), 1e-6);
  }

  @Test
  void cableSpringCompensationAppliesOutsideNeutralZone() {
    assertEquals(0.0, TurretMath.cableSpringFeedForwardVolts(20.0, 53.0, -47.0, 0.45), 1e-6);
    assertEquals(0.45, TurretMath.cableSpringFeedForwardVolts(80.0, 53.0, -47.0, 0.45), 1e-6);
    assertEquals(-0.45, TurretMath.cableSpringFeedForwardVolts(-80.0, 53.0, -47.0, 0.45), 1e-6);
  }
}
