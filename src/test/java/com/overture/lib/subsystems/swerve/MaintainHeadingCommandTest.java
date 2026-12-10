// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.tunables.MockTunableBackend;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class MaintainHeadingCommandTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    Tunables.reset();
    tunableBackend = new MockTunableBackend();
    Tunables.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    Tunables.reset();
    Logging.resetSink();
  }

  @Test
  void yawRateDampingAppliesDeadbandProportionalGainClampAndYieldsToDriverInput() {
    HeadingHoldMath.Config cfg = HeadingHoldMath.Config.defaults();

    // Within gyro deadband (1.5 deg/s = ~0.026 rad/s): zero correction.
    assertTrue(HeadingHoldMath.isArmed(true, 0.0, cfg));
    assertEquals(0.0, HeadingHoldMath.computeDampingOmega(true, 0.0, 0.02, cfg), 1e-9);

    // Unwanted CCW spin of +1.0 rad/s -> negative counter-rotation opposing spin.
    double corr = HeadingHoldMath.computeDampingOmega(true, 0.0, 1.0, cfg);
    double expected = -cfg.dampingGain() * (1.0 - cfg.omegaDeadbandRadPerSec());
    assertEquals(expected, corr, 1e-9);

    // Huge spin saturates symmetrically at +/- maxCorrectionRadPerSec.
    assertEquals(
        -cfg.maxCorrectionRadPerSec(),
        HeadingHoldMath.computeDampingOmega(true, 0.0, 10.0, cfg),
        1e-9);
    assertEquals(
        cfg.maxCorrectionRadPerSec(),
        HeadingHoldMath.computeDampingOmega(true, 0.0, -10.0, cfg),
        1e-9);

    // Driver moves rotation stick outside deadband or disabled -> disarmed, zero correction.
    assertFalse(HeadingHoldMath.isArmed(true, 0.25, cfg));
    assertEquals(0.0, HeadingHoldMath.computeDampingOmega(true, 0.25, 1.5, cfg), 1e-9);
    assertEquals(0.0, HeadingHoldMath.computeDampingOmega(false, 0.0, 1.5, cfg), 1e-9);
  }

  @Test
  void commandDampsUnwantedSpinYieldsToAimOverrideAndNeverSnapsBackAfterAiming() {
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
            .moduleGeometryMeters(Units.inchesToMeters(22.25), Units.inchesToMeters(21.75))
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                Units.inchesToMeters(4.0))
            .massKg(60.0)
            .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
            .currentLimitsAmps(120.0, 60.0)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                new ModuleWiring("Back Right", 6, 5, 10, 0.0))
            .build();

    InMemoryDrivetrainIO io = new InMemoryDrivetrainIO();
    double[] now = {1.0};
    double[] stick = {0.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      MaintainHeadingCommand cmd =
          new MaintainHeadingCommand(
              chassis, () -> stick[0], HeadingHoldMath.Config.defaults(), () -> true);
      assertTrue(cmd.getRequirements().isEmpty());
      cmd.initialize();

      // Unwanted +1.0 rad/s spin while rotation stick is centered -> commands negative
      // counter-rate.
      io.gyroOmegaRadPerSec = 1.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      cmd.execute();
      chassis.flushOutputs();
      assertTrue(cmd.isActive());
      assertTrue(cmd.getLastDampingOmegaRadPerSec() < -1.0);
      assertTrue(
          io.lastCommandedChassisSpeeds(cfg).omegaRadiansPerSecond < -0.2,
          "expected counter-rotating omega to damp unwanted +1.0 rad/s spin");
      assertTrue(logSink.booleans.get("/Swerve/MaintainHeading/Active"));

      // Aiming override rotates robot to +45 deg with desired omega = +2.0 rad/s -> yields cleanly.
      io.yaw = Rotation2d.fromDegrees(45.0);
      io.gyroOmegaRadPerSec = 2.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds(0.0, 0.0, 2.0));
      cmd.execute();
      chassis.flushOutputs();
      assertFalse(cmd.isActive());
      assertEquals(0.0, cmd.getLastDampingOmegaRadPerSec(), 1e-9);

      // Aiming ends with robot stationary at +45 deg -> zero snap-back toward 0 deg.
      io.gyroOmegaRadPerSec = 0.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      cmd.execute();
      chassis.flushOutputs();
      assertTrue(cmd.isActive());
      assertEquals(0.0, cmd.getLastDampingOmegaRadPerSec(), 1e-9);
    }
  }
}
