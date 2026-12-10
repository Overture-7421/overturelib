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
  void yawRateDampingAttenuates5HzJitterHoldsDcRejectionAndNeverRebounds() {
    HeadingHoldMath.Config cfg = HeadingHoldMath.Config.defaults();

    // Within gyro deadband: armed with zero correction.
    HeadingHoldMath.Result idle = HeadingHoldMath.step(0.0, true, 0.0, 0.02, 0.02, cfg);
    assertTrue(idle.active());
    assertEquals(0.0, idle.dampingOmegaRadPerSec(), 1e-9);

    // 5 Hz sinusoidal yaw oscillation (straight-line jitter mode): peak correction must stay well
    // below 1.0x input amplitude to preserve Nyquist gain margin.
    double filt = 0.0;
    double peak5Hz = 0.0;
    for (int i = 0; i < 60; i++) {
      double t = i * 0.01;
      double meas = Math.sin(2.0 * Math.PI * 5.0 * t);
      HeadingHoldMath.Result r = HeadingHoldMath.step(filt, true, 0.0, meas, 0.01, cfg);
      filt = r.filteredOmegaRadPerSec();
      if (i >= 20) {
        peak5Hz = Math.max(peak5Hz, Math.abs(r.dampingOmegaRadPerSec()));
      }
    }
    assertTrue(
        peak5Hz < 0.65,
        "expected strong attenuation at 5 Hz crossover to prevent hunting, got " + peak5Hz);

    // Sustained +1.0 rad/s drift converges toward full DC damping clamped to maxCorrection.
    filt = 0.0;
    HeadingHoldMath.Result steady = new HeadingHoldMath.Result(false, 0.0, 0.0);
    for (int i = 0; i < 150; i++) {
      steady = HeadingHoldMath.step(filt, true, 0.0, 1.0, 0.02, cfg);
      filt = steady.filteredOmegaRadPerSec();
    }
    assertEquals(-cfg.maxCorrectionRadPerSec(), steady.dampingOmegaRadPerSec(), 1e-3);

    // Decelerating spin crosses zero -> filtered state clamps immediately to 0 (zero rebound).
    HeadingHoldMath.Result zeroCross = HeadingHoldMath.step(filt, true, 0.0, 0.0, 0.02, cfg);
    assertEquals(0.0, zeroCross.filteredOmegaRadPerSec(), 1e-9);
    assertEquals(0.0, zeroCross.dampingOmegaRadPerSec(), 1e-9);

    // Driver moves stick outside deadband or disabled -> disarmed and resets filter state.
    HeadingHoldMath.Result disarmed = HeadingHoldMath.step(0.8, true, 0.25, 1.5, 0.02, cfg);
    assertFalse(disarmed.active());
    assertEquals(0.0, disarmed.filteredOmegaRadPerSec(), 1e-9);
    assertEquals(0.0, disarmed.dampingOmegaRadPerSec(), 1e-9);
    HeadingHoldMath.Result disabled = HeadingHoldMath.step(0.8, false, 0.0, 1.5, 0.02, cfg);
    assertFalse(disabled.active());
    assertEquals(0.0, disabled.dampingOmegaRadPerSec(), 1e-9);
  }

  private static SwerveChassisConfig.Builder baseConfigBuilder() {
    return SwerveChassisConfig.builder()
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
            new ModuleWiring("Back Right", 6, 5, 10, 0.0));
  }

  @Test
  void builtInChassisDampingIsEnabledByDefaultInTeleopAndBypassesAutoXModeAndDisable() {
    SwerveChassisConfig cfg = baseConfigBuilder().build();
    InMemoryDrivetrainIO io = new InMemoryDrivetrainIO();
    double[] now = {1.0};
    boolean[] teleop = {true};
    try (SwerveChassis chassis =
        new SwerveChassis(
            cfg,
            io,
            () -> now[0],
            () -> true,
            () -> teleop[0],
            new com.overture.lib.robots.OvertureLoop())) {
      assertTrue(chassis.isBuiltInYawRateDampingEnabled());

      // No MaintainHeadingCommand scheduled: sustained +1.0 rad/s spin in teleop -> damped.
      io.gyroOmegaRadPerSec = 1.0;
      for (int i = 0; i < 20; i++) {
        now[0] += 0.02;
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisSpeeds());
        chassis.flushOutputs();
      }
      assertTrue(chassis.isYawRateDampingActive());
      assertTrue(chassis.getLastYawRateDampingOmegaRadPerSec() < -1.0);
      assertTrue(
          io.lastCommandedChassisSpeeds(cfg).omegaRadiansPerSecond < -0.5,
          "expected built-in damping to oppose sustained +1.0 rad/s spin");
      assertTrue(logSink.booleans.get("/Swerve/YawRateDamping/Active"));

      // Aiming modifier commands +2.0 rad/s -> built-in damping disarms cleanly.
      io.yaw = Rotation2d.fromDegrees(45.0);
      io.gyroOmegaRadPerSec = 2.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      chassis.addSpeedModifier((desired, state) -> desired.omegaRadiansPerSecond = 2.0);
      chassis.flushOutputs();
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);

      // Aiming ends with robot stationary at +45 deg -> zero snap-back toward 0 deg.
      io.gyroOmegaRadPerSec = 0.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      chassis.flushOutputs();
      assertTrue(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);

      // Autonomous mode -> built-in damping bypasses cleanly.
      teleop[0] = false;
      io.gyroOmegaRadPerSec = 1.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      chassis.flushOutputs();
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);

      // X-mode in teleop -> built-in damping bypasses cleanly.
      teleop[0] = true;
      now[0] += 0.02;
      chassis.periodic();
      chassis.requestXMode();
      chassis.flushOutputs();
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);
    }

    // Explicit opt-out via SwerveChassisConfig.Builder.disableYawRateDamping().
    SwerveChassisConfig disabledCfg = baseConfigBuilder().disableYawRateDamping().build();
    InMemoryDrivetrainIO disabledIo = new InMemoryDrivetrainIO();
    now[0] = 1.0;
    try (SwerveChassis chassis =
        new SwerveChassis(disabledCfg, disabledIo, () -> now[0], () -> true)) {
      assertFalse(chassis.isBuiltInYawRateDampingEnabled());
      disabledIo.gyroOmegaRadPerSec = 1.5;
      for (int i = 0; i < 10; i++) {
        now[0] += 0.02;
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisSpeeds());
        chassis.flushOutputs();
      }
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);
    }
  }

  @Test
  @SuppressWarnings("deprecation")
  void deprecatedCommandStillWorksWhenBuiltInDampingDisabled() {
    SwerveChassisConfig cfg = baseConfigBuilder().disableYawRateDamping().build();
    InMemoryDrivetrainIO io = new InMemoryDrivetrainIO();
    double[] now = {1.0};
    double[] stick = {0.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      MaintainHeadingCommand cmd =
          new MaintainHeadingCommand(
              chassis, () -> stick[0], HeadingHoldMath.Config.defaults(), () -> true);
      assertTrue(cmd.getRequirements().isEmpty());
      cmd.initialize();

      // Sustained +1.0 rad/s spin while rotation stick is centered -> builds negative counter-rate.
      io.gyroOmegaRadPerSec = 1.0;
      for (int i = 0; i < 20; i++) {
        now[0] += 0.02;
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisSpeeds());
        cmd.execute();
        chassis.flushOutputs();
      }
      assertTrue(cmd.isActive());
      assertTrue(cmd.getLastDampingOmegaRadPerSec() < -1.0);
      assertTrue(
          io.lastCommandedChassisSpeeds(cfg).omegaRadiansPerSecond < -0.5,
          "expected counter-rotating omega to damp sustained +1.0 rad/s spin");
      assertTrue(logSink.booleans.get("/Swerve/MaintainHeading/Active"));
    }
  }
}
