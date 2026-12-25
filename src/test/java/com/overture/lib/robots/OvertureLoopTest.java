// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class OvertureLoopTest {
  @BeforeEach
  void setUp() {
    HAL.initialize();
    Logging.registerSink(new MockLogSink());
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    Logging.resetSink();
  }

  @Test
  void isolatedLoopExecutesPeriodicThenCommandsThenPostFlushHooksInOrder() throws Exception {
    List<String> events = new ArrayList<>();
    SubsystemBase sub =
        new SubsystemBase() {
          @Override
          public void periodic() {
            events.add("periodic");
          }
        };
    Command cmd = sub.run(() -> events.add("command"));
    CommandScheduler.getInstance().schedule(cmd);

    try (OvertureLoop loop = new OvertureLoop()) {
      try (AutoCloseable reg = loop.registerHook(() -> events.add("flush"))) {
        loop.executeCycle();
      }
      assertEquals(List.of("periodic", "command", "flush"), events);

      events.clear();
      loop.executeCycle();
      assertEquals(List.of("periodic", "command"), events);
    }
  }

  @Test
  void separateLoopInstancesDoNotSharePostFlushHooks() throws Exception {
    List<String> events = new ArrayList<>();
    try (OvertureLoop loopA = new OvertureLoop();
        OvertureLoop loopB = new OvertureLoop()) {
      loopA.registerHook(() -> events.add("A"));
      loopB.registerHook(() -> events.add("B"));

      loopA.executeCycle();
      assertEquals(List.of("A"), events);

      events.clear();
      loopB.executeCycle();
      assertEquals(List.of("B"), events);
    }
  }

  @Test
  void staticRunDelegatesToDefaultLoop() throws Exception {
    List<String> events = new ArrayList<>();
    try (AutoCloseable reg = OvertureLoop.registerPostFlush(() -> events.add("default-flush"))) {
      OvertureLoop.run();
    }
    assertEquals(List.of("default-flush"), events);
  }
}
