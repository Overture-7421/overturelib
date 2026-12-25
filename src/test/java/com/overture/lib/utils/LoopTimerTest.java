// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class LoopTimerTest {
  private MockLogSink sink;

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @BeforeEach
  void setUp() {
    sink = new MockLogSink();
    Logging.registerSink(sink);
  }

  @AfterEach
  void tearDown() {
    Logging.resetSink();
  }

  @Test
  void marksStageDurationsAndFlagsOverruns() {
    double[] now = {10.0};
    try (LoopTimer timer = new LoopTimer("/Test/Loop", 20.0, () -> now[0])) {
      timer.begin();
      now[0] += 0.004;
      assertEquals(4.0, timer.mark("Sensors"), 1e-9);
      now[0] += 0.006;
      assertEquals(6.0, timer.mark("Dynamics"), 1e-9);
      now[0] += 0.002;
      double total = timer.end();
      assertEquals(12.0, total, 1e-9);
      assertEquals(12.0, timer.getLastTotalMs(), 1e-9);
      assertFalse(timer.isOverrun());
      assertEquals(4.0, sink.doubles.get("/Test/Loop/Sensors"), 1e-9);
      assertEquals(6.0, sink.doubles.get("/Test/Loop/Dynamics"), 1e-9);
      assertEquals(12.0, sink.doubles.get("/Test/Loop/Total"), 1e-9);

      timer.begin();
      now[0] += 0.025;
      assertEquals(25.0, timer.end(), 1e-9);
      assertTrue(timer.isOverrun());

      timer.begin();
      now[0] -= 0.005;
      assertEquals(0.0, timer.mark("Skewed"), 1e-9);
      assertEquals(0.0, timer.end(), 1e-9);
      assertFalse(timer.isOverrun());
    }
  }

  @Test
  void rejectsInvalidPrefixOrThreshold() {
    assertThrows(IllegalArgumentException.class, () -> new LoopTimer("", 20.0, () -> 0.0));
    assertThrows(IllegalArgumentException.class, () -> new LoopTimer("/Ok", 0.0, () -> 0.0));
    assertThrows(IllegalArgumentException.class, () -> new LoopTimer("/Ok", Double.NaN, () -> 0.0));
  }
}
