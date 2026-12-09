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
    OvertureLoop.clearPostFlushes();
  }

  @AfterEach
  void tearDown() {
    OvertureLoop.clearPostFlushes();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    Logging.resetSink();
  }

  @Test
  void runExecutesPeriodicThenCommandsThenPostFlushHooksInOrder() throws Exception {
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

    try (AutoCloseable reg = OvertureLoop.registerPostFlush(() -> events.add("flush"))) {
      OvertureLoop.run();
    }

    assertEquals(List.of("periodic", "command", "flush"), events);

    events.clear();
    OvertureLoop.run();
    assertEquals(List.of("periodic", "command"), events);
  }
}
