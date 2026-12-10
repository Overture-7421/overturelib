// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.math.InterpolatingTable;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class FlywheelMechanismTest {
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
  void coastsAtZeroTracksShotSolutionAndSupportsMotionMagicVelocity() {
    InterpolatingTable table = new InterpolatingTable(2.0, 25.0, 4.0, 30.0);
    FlywheelMechanism.Config cfg =
        FlywheelMechanism.Config.builder("Shooter", 22, new CANBus("rio"))
            .addFollower(23, false)
            .gearRatio(5.0 / 3.0)
            .wheelRadiusMeters(0.0508)
            .idleVelocityRps(18.0)
            .toleranceRps(2.0)
            .useMotionMagicVelocity(true)
            .motionMagic(0.0, 100.0)
            .pid(1.2, 0.0, 0.0)
            .feedforward(0.0, 0.212)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(2);
    ShotSolution sol =
        new ShotSolution(
            Translation2d.kZero,
            Translation2d.kZero,
            Translation2d.kZero,
            Rotation2d.kZero,
            0.0,
            0.0,
            0.0,
            3.0,
            3.0,
            1.1,
            true);

    try (FlywheelMechanism flywheel = new FlywheelMechanism(cfg, io, () -> 1.0, () -> true)) {
      // Zero speed commands 0 V coast rather than active VelocityVoltage braking.
      flywheel.setTargetVelocityRps(0.0);
      assertEquals(InMemoryMechanismIO.Mode.VOLTAGE, io.lastMode);
      assertEquals(0.0, io.lastCommandValue, 1e-6);

      // ShotSolution tracking interpolates 27.5 RPS at 3.0 m using MotionMagicVelocityVoltage.
      Command track = flywheel.trackShotSolution(() -> sol, table);
      CommandScheduler.getInstance().schedule(track);
      CommandScheduler.getInstance().run();
      assertEquals(InMemoryMechanismIO.Mode.MOTION_MAGIC_VELOCITY, io.lastMode);
      assertEquals(27.5, io.lastCommandValue, 1e-6);
      assertFalse(flywheel.isAtSpeedFor(sol, table));

      io.velocityUnitsPerSec = 26.8;
      flywheel.periodic();
      assertTrue(flywheel.isAtSpeedFor(sol, table));
      assertEquals(26.8 * 60.0, flywheel.getVelocityRpm(), 1e-6);
      assertEquals(26.8 * 2.0 * Math.PI * 0.0508, flywheel.getSurfaceSpeedMps(), 1e-6);
      assertEquals(26.8, logSink.doubles.get("/Shooter/VelocityRps"), 1e-6);

      // Live speed trim shifts non-zero targets without preventing zero coast.
      flywheel.addOffsetRps(1.5);
      flywheel.setTargetVelocityRps(25.0);
      assertEquals(26.5, flywheel.getTargetRps(), 1e-6);
      flywheel.stop();
      assertEquals(0.0, flywheel.getTargetRps(), 1e-6);
      assertEquals(InMemoryMechanismIO.Mode.VOLTAGE, io.lastMode);
    }
  }
}
