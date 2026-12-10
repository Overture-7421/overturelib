// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.sensors.CanCoderConfig;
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

class TurretMechanismTest {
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
  void hybridControlUsesMotionMagicForWrapsAndVelocityFfPositionForTracking() {
    TurretMechanism.Config cfg =
        TurretMechanism.Config.builder("Turret", 26, new CANBus("rio"))
            .gearRatio(50.0)
            .rangeDegrees(-205.0, 205.0)
            .startingAngleDegrees(0.0)
            .wrapHysteresisDegrees(12.0)
            .wrapProfileThresholdDegrees(20.0)
            .targetDeadbandDegrees(0.20)
            .toleranceDegrees(4.0)
            .pid(68.0, 0.0, 2.0)
            .feedforward(0.0, 4.88)
            .motionMagic(2.2, 14.0)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    try (TurretMechanism turret = new TurretMechanism(cfg, io, null, () -> 1.0, () -> true)) {
      // Small error (10 deg <= 20 deg threshold) -> direct PositionVoltage with velocity FF.
      turret.setTargetRobotRelative(Rotation2d.fromDegrees(10.0), Math.PI);
      assertEquals(InMemoryMechanismIO.Mode.POSITION, io.lastMode);
      assertEquals(10.0 / 360.0, io.lastCommandValue, 1e-6);
      assertEquals(0.5, io.lastVelocityFF, 1e-6);
      assertFalse(turret.isWrapping());

      // Large wrap (150 deg > 20 deg threshold) -> profiled MotionMagicVoltage.
      turret.setTargetRobotRelative(Rotation2d.fromDegrees(150.0), 0.2);
      assertEquals(InMemoryMechanismIO.Mode.MOTION_MAGIC_POSITION, io.lastMode);
      assertEquals(150.0 / 360.0, io.lastCommandValue, 1e-6);
      assertTrue(turret.isWrapping());

      // Track ShotSolution relative to rotated chassis heading.
      io.positionUnits = 150.0 / 360.0;
      turret.periodic();
      ShotSolution sol =
          new ShotSolution(
              Translation2d.kZero,
              Translation2d.kZero,
              Translation2d.kZero,
              Rotation2d.fromDegrees(180.0),
              0.0,
              0.0,
              -1.0,
              3.5,
              3.5,
              1.1,
              true);
      Command track = turret.trackSolution(() -> sol, () -> Rotation2d.fromDegrees(25.0));
      CommandScheduler.getInstance().schedule(track);
      CommandScheduler.getInstance().run();

      // Field aim 180 deg - chassis 25 deg = +155 deg robot-relative (5 deg error ->
      // PositionVoltage).
      assertEquals(155.0, turret.getTargetDegrees(), 1e-6);
      assertEquals(InMemoryMechanismIO.Mode.POSITION, io.lastMode);
      assertEquals(-1.0 / (2.0 * Math.PI), io.lastVelocityFF, 1e-6);
      assertEquals(
          175.0, turret.getFieldMuzzleHeading(Rotation2d.fromDegrees(25.0)).getDegrees(), 1e-6);
    }
  }

  @Test
  void seedsFromDualEncodersOnBootAndDetectsSlippedGearFaults() {
    CanCoderConfig enc1 = new CanCoderConfig();
    enc1.CanCoderId = 24;
    CanCoderConfig enc2 = new CanCoderConfig();
    enc2.CanCoderId = 28;
    DualEncoderConfig dualCfg =
        DualEncoderConfig.of(enc1, enc2, 100.0, 28.0, 26.0)
            .withMaxResidualDegrees(10.0)
            .withMaxConsecutiveFaults(3);

    TurretMechanism.Config cfg =
        TurretMechanism.Config.builder("Turret", 23, new CANBus("rio"))
            .gearRatio(50.0)
            .rangeDegrees(-219.0, 207.0)
            .dualEncoders(dualCfg)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    InMemoryDualEncoderIO dualIO = new InMemoryDualEncoderIO();
    // Robot boots with physical turret already twisted to -173.5 deg!
    dualIO.setTrueTurretAngleDegrees(-173.5, 100.0, 28.0, 26.0);

    try (TurretMechanism turret = new TurretMechanism(cfg, io, dualIO, () -> 1.0, () -> true)) {
      assertEquals(-173.5, turret.getAngleDegrees(), 1e-5);
      assertTrue(turret.isEncoderHealthy());
      assertTrue(turret.getLastDualEncoderSolution().isPresent());

      // Inject slipped gear on encoder 2 for 3 consecutive periodic ticks -> unhealthy.
      dualIO.encoder2Degrees = DualEncoderMath.normalizeDegrees360(dualIO.encoder2Degrees + 13.8);
      turret.periodic();
      turret.periodic();
      assertTrue(turret.isEncoderHealthy());
      turret.periodic();
      assertFalse(turret.isEncoderHealthy());
      assertFalse(logSink.booleans.get("/Turret/DualEncoder/Healthy"));

      // Restore encoder 2 agreement and reseed cleanly.
      dualIO.setTrueTurretAngleDegrees(92.0, 100.0, 28.0, 26.0);
      assertTrue(turret.reseedFromEncoders());
      assertEquals(92.0, turret.getAngleDegrees(), 1e-5);
      assertTrue(turret.isEncoderHealthy());
    }
  }

  @Test
  void supportsContinuousModeDeadZoneReachabilityAndRejectsInsufficientCrtRange() {
    // 1. Continuous 360-deg turret takes shortest path across +/-180.
    TurretMechanism.Config contCfg =
        TurretMechanism.Config.builder("ContTurret", 26, new CANBus("rio"))
            .gearRatio(50.0)
            .continuous()
            .startingAngleDegrees(170.0)
            .build();
    InMemoryMechanismIO contIo = new InMemoryMechanismIO(1);
    try (TurretMechanism cont = new TurretMechanism(contCfg, contIo, null, () -> 1.0, () -> true)) {
      cont.setTargetRobotRelative(Rotation2d.fromDegrees(-170.0), 0.0);
      assertEquals(190.0, cont.getTargetDegrees(), 1e-6);
      assertTrue(cont.isTargetReachable());
    }

    // 2. Narrow turret [-90, +90] flags unreachable targets in dead zone so isAimed() stays false.
    TurretMechanism.Config narrowCfg =
        TurretMechanism.Config.builder("NarrowTurret", 27, new CANBus("rio"))
            .gearRatio(50.0)
            .rangeDegrees(-90.0, 90.0)
            .startingAngleDegrees(90.0)
            .build();
    InMemoryMechanismIO narrowIo = new InMemoryMechanismIO(1);
    try (TurretMechanism narrow =
        new TurretMechanism(narrowCfg, narrowIo, null, () -> 1.0, () -> true)) {
      narrow.setTargetRobotRelative(Rotation2d.fromDegrees(150.0), 0.0);
      assertEquals(90.0, narrow.getTargetDegrees(), 1e-6);
      assertFalse(narrow.isTargetReachable());
      assertFalse(narrow.isAimed());
    }

    // 3. Rejects CRT gear pair whose unique range is smaller than the turret travel span.
    CanCoderConfig e1 = new CanCoderConfig();
    e1.CanCoderId = 1;
    CanCoderConfig e2 = new CanCoderConfig();
    e2.CanCoderId = 2;
    // lcm(20, 30) / 100 * 360 = 216 deg < 400 deg span.
    DualEncoderConfig tooSmall = DualEncoderConfig.of(e1, e2, 100.0, 20.0, 30.0);
    assertThrows(
        IllegalStateException.class,
        () ->
            TurretMechanism.Config.builder("BadCrt", 28, new CANBus("rio"))
                .gearRatio(50.0)
                .rangeDegrees(-200.0, 200.0)
                .dualEncoders(tooSmall)
                .build());
  }

  @Test
  void retriesDualEncoderCrtSeedingAutomaticallyOnceSensorsConnectAfterBoot() {
    CanCoderConfig e1 = new CanCoderConfig();
    e1.CanCoderId = 31;
    CanCoderConfig e2 = new CanCoderConfig();
    e2.CanCoderId = 32;
    DualEncoderConfig dualCfg =
        DualEncoderConfig.of(e1, e2, 100.0, 28.0, 26.0).withVerifyContinuously(false);
    TurretMechanism.Config cfg =
        TurretMechanism.Config.builder("DelayedCrtTurret", 29, new CANBus("rio"))
            .gearRatio(50.0)
            .rangeDegrees(-205.0, 205.0)
            .dualEncoders(dualCfg)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    InMemoryDualEncoderIO dualIO = new InMemoryDualEncoderIO();
    // Simulate CANcoders offline during robot constructor boot tick.
    dualIO.encoder1Connected = false;
    dualIO.encoder2Connected = false;

    try (TurretMechanism turret = new TurretMechanism(cfg, io, dualIO, () -> 1.0, () -> true)) {
      assertEquals(0.0, turret.getAngleDegrees(), 1e-6);
      assertFalse(turret.isEncoderHealthy());

      // Encoders come online on a later tick at true angle +162.5 deg -> auto-seeds without manual
      // reseed call even when verifyContinuously is false.
      dualIO.encoder1Connected = true;
      dualIO.encoder2Connected = true;
      dualIO.setTrueTurretAngleDegrees(162.5, 100.0, 28.0, 26.0);
      turret.periodic();

      assertTrue(turret.isEncoderHealthy());
      assertEquals(162.5, turret.getAngleDegrees(), 1e-5);
      assertEquals(162.5, turret.getTargetDegrees(), 1e-5);
    }
  }
}
