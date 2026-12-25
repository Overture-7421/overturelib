// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.util.Alert;

class PhoenixUtilTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @Test
  void tryUntilOKReturnsImmediatelyOnFirstSuccess() {
    AtomicInteger calls = new AtomicInteger();
    StatusCode result =
        PhoenixUtil.tryUntilOK(
            5,
            () -> {
              calls.incrementAndGet();
              return StatusCode.OK;
            });
    assertEquals(StatusCode.OK, result);
    assertEquals(1, calls.get());
  }

  @Test
  void tryUntilOKRetriesTransientErrorsUntilSuccess() {
    AtomicInteger calls = new AtomicInteger();
    StatusCode result =
        PhoenixUtil.tryUntilOK(
            5, () -> calls.incrementAndGet() < 3 ? StatusCode.TxTimeout : StatusCode.OK);
    assertEquals(StatusCode.OK, result);
    assertEquals(3, calls.get());
  }

  @Test
  void tryUntilOKReturnsLastStatusAfterExhaustingAttemptsAndNormalizesNull() {
    AtomicInteger calls = new AtomicInteger();
    StatusCode timeout =
        PhoenixUtil.tryUntilOK(
            4,
            () -> {
              calls.incrementAndGet();
              return StatusCode.RxTimeout;
            });
    assertEquals(StatusCode.RxTimeout, timeout);
    assertEquals(4, calls.get());

    assertEquals(StatusCode.GeneralError, PhoenixUtil.tryUntilOK(2, () -> null));
    assertThrows(
        IllegalArgumentException.class, () -> PhoenixUtil.tryUntilOK(0, () -> StatusCode.OK));
  }

  @Test
  void applyWithAlertLatchesOnFailureAndClearsOnRecovery() {
    try (Alert alert = new Alert("Devices", "TestPhoenixConfig", "initial", Alert.Level.HIGH)) {
      AtomicInteger calls = new AtomicInteger();
      boolean failed =
          PhoenixUtil.applyWithAlert(
              3,
              () -> {
                calls.incrementAndGet();
                return StatusCode.TxTimeout;
              },
              alert,
              "Motor 7@OverCANivore");

      assertFalse(failed);
      assertEquals(3, calls.get());
      assertTrue(alert.get());
      assertTrue(alert.getText().contains("Motor 7@OverCANivore"));
      assertTrue(alert.getText().contains(StatusCode.TxTimeout.getName()));

      boolean recovered =
          PhoenixUtil.applyWithAlert(3, () -> StatusCode.OK, alert, "Motor 7@OverCANivore");
      assertTrue(recovered);
      assertFalse(alert.get());
    }
  }

  @Test
  void applyRuntimeConfigRetriesAndReturnsStatusWithoutThrowing() {
    AtomicInteger okCalls = new AtomicInteger();
    assertTrue(
        PhoenixUtil.applyRuntimeConfig(
            () -> okCalls.incrementAndGet() == 2 ? StatusCode.OK : StatusCode.TxTimeout,
            "Swerve drive motor 4"));
    assertEquals(2, okCalls.get());

    AtomicInteger failCalls = new AtomicInteger();
    assertFalse(
        PhoenixUtil.applyRuntimeConfig(
            () -> {
              failCalls.incrementAndGet();
              return StatusCode.RxTimeout;
            },
            "Swerve drive motor 4"));
    assertEquals(PhoenixUtil.kDefaultRuntimeAttempts, failCalls.get());
  }

  @Test
  void formatBusLabelHandlesNullEmptyAndNamedBuses() {
    assertEquals("", PhoenixUtil.formatBusLabel(null));
    assertEquals("", PhoenixUtil.formatBusLabel(new CANBus("")));
    assertEquals("@OverCANivore", PhoenixUtil.formatBusLabel(new CANBus("OverCANivore")));
  }
}
