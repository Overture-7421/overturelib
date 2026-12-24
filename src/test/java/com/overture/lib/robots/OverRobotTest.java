// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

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
import org.wpilib.units.Units;

class OverRobotTest {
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
  void robotPeriodicRunsBeforeLoopOvertureLoopAndAfterLoopInOrder() throws Exception {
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

    try (OvertureLoop isolatedLoop = new OvertureLoop();
        OverRobot robot =
            new OverRobot(RobotConstants.kLoopTime, isolatedLoop) {
              @Override
              protected void beforeLoop() {
                events.add("before");
              }

              @Override
              protected void afterLoop() {
                events.add("after");
              }
            }) {
      assertSame(isolatedLoop, robot.getLoop());
      try (AutoCloseable reg = robot.getLoop().registerHook(() -> events.add("flush"))) {
        robot.robotPeriodic();
      }
    }

    assertEquals(List.of("before", "periodic", "command", "flush", "after"), events);
  }

  @Test
  void constructorsPreservePeriodAndWireDefaultLoop() {
    try (OverRobot defaultRobot = new OverRobot() {}) {
      assertEquals(RobotConstants.kLoopTime, defaultRobot.getPeriod(), 1e-9);
      assertSame(OvertureLoop.defaultLoop(), defaultRobot.getLoop());
    }

    try (OverRobot secondsRobot = new OverRobot(0.01) {}) {
      assertEquals(0.01, secondsRobot.getPeriod(), 1e-9);
      assertSame(OvertureLoop.defaultLoop(), secondsRobot.getLoop());
    }

    try (OverRobot timeRobot = new OverRobot(Units.Milliseconds.of(25.0)) {}) {
      assertEquals(0.025, timeRobot.getPeriod(), 1e-9);
      assertSame(OvertureLoop.defaultLoop(), timeRobot.getLoop());
    }

    try (OverRobot freqRobot = new OverRobot(Units.Hertz.of(100.0)) {}) {
      assertEquals(0.01, freqRobot.getPeriod(), 1e-9);
      assertSame(OvertureLoop.defaultLoop(), freqRobot.getLoop());
    }
  }
}
