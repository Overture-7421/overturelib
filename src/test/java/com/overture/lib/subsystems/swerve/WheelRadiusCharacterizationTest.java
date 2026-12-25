// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class WheelRadiusCharacterizationTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @BeforeEach
  void setUp() {
    TunableRegistry.reset();
    tunableBackend = new MockTunableBackend();
    TunableRegistry.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    TunableRegistry.reset();
    Logging.resetSink();
  }

  @Test
  void recoversFourPercentWornWheelRadiusWithinOnePercentAndRoutesSteerVoltage() {
    double nominalDiameterM = UnitConversions.inchesToMeters(4.0);
    double nominalRadiusM = nominalDiameterM * 0.5;
    double trueRadiusRatio = 0.96; // 4% tread wear.
    double expectedRadiusM = nominalRadiusM * trueRadiusRatio;

    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
            .moduleGeometryMeters(
                UnitConversions.inchesToMeters(22.25), UnitConversions.inchesToMeters(21.75))
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                nominalDiameterM)
            .massKg(60.0)
            .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
            .currentLimitsAmps(120.0, 60.0)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                new ModuleWiring("Back Right", 6, 5, 10, 0.0))
            .build();
    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.kinematic(cfg, trueRadiusRatio);
    double[] now = {1.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      WheelRadiusCharacterizationCommand cmd =
          new WheelRadiusCharacterizationCommand(chassis, 1.2, 0.8, () -> now[0]);
      chassis.periodic();
      cmd.initialize();

      for (int i = 0; i < 300; i++) {
        now[0] += 0.02;
        io.advance(0.02);
        chassis.periodic();
        cmd.execute();
        chassis.flushOutputs();
      }

      assertTrue(cmd.hasReliableEstimate());
      double relErr =
          Math.abs(cmd.getEstimatedWheelRadiusMeters() - expectedRadiusM) / expectedRadiusM;
      assertTrue(relErr < 0.01, "expected <1% radius error, got " + (relErr * 100.0) + "%");
      assertEquals(
          cmd.getEstimatedWheelRadiusMeters(),
          logSink.doubles.get("/Swerve/Characterization/WheelRadiusMeters"),
          1e-9);

      chassis.steerSysIdVoltage(3.5);
      assertEquals(3.5, io.lastTurnSysIdVolts(), 1e-9);
    }
  }
}
