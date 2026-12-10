// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class RollerMechanismTest {
  private MockLogSink logSink;

  @BeforeEach
  void setUp() {
    HAL.initialize(500, 0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    Logging.resetSink();
  }

  @Test
  void runsGatedVoltageVelocityAndDebouncedStallCapture() {
    RollerMechanism.Config cfg =
        RollerMechanism.Config.builder("Indexer", 25, new CANBus("rio"))
            .neutralMode(NeutralMode.BRAKE)
            .stallDetection(new StallDetectionConfig(25.0, 5.0, 0.10))
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    AtomicReference<Double> clock = new AtomicReference<>(0.0);
    AtomicBoolean ready = new AtomicBoolean(false);

    try (RollerMechanism roller = new RollerMechanism(cfg, io, clock::get, () -> true)) {
      Command feed = roller.runVoltsWhen(ready::get, 11.5);
      CommandScheduler.getInstance().schedule(feed);

      clock.set(0.02);
      CommandScheduler.getInstance().run();
      assertEquals(0.0, io.lastCommandValue, 1e-6);

      ready.set(true);
      clock.set(0.04);
      CommandScheduler.getInstance().run();
      assertEquals(11.5, io.lastCommandValue, 1e-6);

      feed.cancel();
      clock.set(0.06);
      CommandScheduler.getInstance().run();
      assertEquals(0.0, io.lastCommandValue, 1e-6);

      // Intake until debounced stall triggers -> drops to holdVolts (1.2 V).
      Command grab = roller.intakeUntilStalled(9.0, 1.2);
      CommandScheduler.getInstance().schedule(grab);
      io.velocityUnitsPerSec = 20.0;
      io.maxStatorCurrentAmps = 10.0;
      clock.set(0.08);
      CommandScheduler.getInstance().run();
      assertEquals(9.0, io.lastCommandValue, 1e-6);
      assertFalse(roller.isStalled());

      // Game piece stalls roller for 0.12 s -> latches stalled and switches to hold voltage.
      io.velocityUnitsPerSec = 1.0;
      io.maxStatorCurrentAmps = 30.0;
      for (int i = 1; i <= 7; i++) {
        clock.set(0.08 + i * 0.02);
        CommandScheduler.getInstance().run();
      }
      assertTrue(roller.isStalled());
      assertEquals(1.2, io.lastCommandValue, 1e-6);
      assertTrue(logSink.booleans.get("/Indexer/Stalled"));
    }
  }
}
