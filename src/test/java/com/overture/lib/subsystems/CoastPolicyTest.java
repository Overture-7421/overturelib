// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class CoastPolicyTest {
  @Test
  void automaticCoastsAfterStandstillDwellStaysLatchedOnMotionAndBrakesOnEnable() {
    CoastPolicy policy = new CoastPolicy();
    assertEquals(CoastRequest.AUTOMATIC, policy.getRequest());

    // Moving while disabled keeps active neutral mode.
    for (int i = 0; i < 40; i++) {
      assertFalse(policy.update(false, false, 0.02));
    }

    // Stopped for 0.48 s stays active; non-finite dt does not falsely trip dwell.
    for (int i = 0; i < 24; i++) {
      assertFalse(policy.update(false, true, 0.02));
    }
    assertFalse(policy.update(false, true, Double.NaN));

    // Crossing 0.50 s switches to coast.
    assertTrue(policy.update(false, true, 0.02));
    assertTrue(policy.isCoasting());

    // Pushing the robot or moving a mechanism by hand while disabled keeps Coast latched.
    assertTrue(policy.update(false, false, 0.02));

    // Enabling immediately restores active neutral mode and clears dwell.
    assertFalse(policy.update(true, true, 0.02));
    assertFalse(policy.isCoasting());
  }

  @Test
  void alwaysBrakeAndAlwaysCoastRespectEnabledSafetyInvariant() {
    CoastPolicy policy = new CoastPolicy(CoastRequest.ALWAYS_BRAKE);
    for (int i = 0; i < 50; i++) {
      assertFalse(policy.update(false, true, 0.02));
    }

    policy.setRequest(CoastRequest.ALWAYS_COAST);
    assertTrue(policy.update(false, false, 0.02));
    assertFalse(policy.update(true, true, 0.02));
    assertFalse(policy.isCoasting());
  }

  @Test
  void alwaysCoastDebouncesBriefBrownoutDisableAfterEnabled() {
    CoastPolicy policy = new CoastPolicy(CoastRequest.ALWAYS_COAST);
    // Actively enabled, then brief brownout disable ticks (< 0.25 s) must not chatter Coast/Brake.
    assertFalse(policy.update(true, false, 0.02));
    for (int i = 0; i < 12; i++) {
      assertFalse(policy.update(false, false, 0.02));
    }
    // Staying disabled past 0.25 s switches to Coast even while still moving.
    assertTrue(policy.update(false, false, 0.02));
    assertTrue(policy.isCoasting());
  }
}
