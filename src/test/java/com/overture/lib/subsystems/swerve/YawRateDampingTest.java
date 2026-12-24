// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

/** Tests for {@link YawRateDampingMath} and built-in 100 Hz damping in {@link SwerveChassis}. */
class YawRateDampingTest {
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
  void yawRateDampingAttenuates5HzJitterHoldsDcRejectionAndNeverRebounds() {
    YawRateDampingMath.Config cfg = YawRateDampingMath.Config.defaults();

    // Within gyro deadband: armed with zero correction.
    YawRateDampingMath.Result idle = YawRateDampingMath.step(0.0, true, 0.02, 0.02, cfg);
    assertTrue(idle.active());
    assertEquals(0.0, idle.dampingOmegaRadPerSec(), 1e-9);

    // 5 Hz sinusoidal yaw oscillation (straight-line jitter mode): peak correction must stay well
    // below 1.0x input amplitude to preserve Nyquist gain margin.
    double filt = 0.0;
    double peak5Hz = 0.0;
    for (int i = 0; i < 60; i++) {
      double t = i * 0.01;
      double meas = Math.sin(2.0 * Math.PI * 5.0 * t);
      YawRateDampingMath.Result r = YawRateDampingMath.step(filt, true, meas, 0.01, cfg);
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
    YawRateDampingMath.Result steady = new YawRateDampingMath.Result(false, 0.0, 0.0);
    for (int i = 0; i < 150; i++) {
      steady = YawRateDampingMath.step(filt, true, 1.0, 0.02, cfg);
      filt = steady.filteredOmegaRadPerSec();
    }
    assertEquals(-cfg.maxCorrectionRadPerSec(), steady.dampingOmegaRadPerSec(), 1e-3);

    // Decelerating spin crosses zero -> filtered state clamps immediately to 0 (zero rebound).
    YawRateDampingMath.Result zeroCross = YawRateDampingMath.step(filt, true, 0.0, 0.02, cfg);
    assertEquals(0.0, zeroCross.filteredOmegaRadPerSec(), 1e-9);
    assertEquals(0.0, zeroCross.dampingOmegaRadPerSec(), 1e-9);

    // Disarmed or disabled config -> resets filter state and outputs 0.
    YawRateDampingMath.Result disarmed = YawRateDampingMath.step(0.8, false, 1.5, 0.02, cfg);
    assertFalse(disarmed.active());
    assertEquals(0.0, disarmed.filteredOmegaRadPerSec(), 1e-9);
    assertEquals(0.0, disarmed.dampingOmegaRadPerSec(), 1e-9);
    YawRateDampingMath.Result disabled =
        YawRateDampingMath.step(0.8, true, 1.5, 0.02, YawRateDampingMath.Config.disabled());
    assertFalse(disabled.active());
    assertEquals(0.0, disabled.dampingOmegaRadPerSec(), 1e-9);
  }

  private static SwerveChassisConfig.Builder baseConfigBuilder() {
    return SwerveChassisConfig.builder()
        .canBus("rio")
        .pigeonId(13)
        .moduleGeometryMeters(
            UnitConversions.inchesToMeters(22.25), UnitConversions.inchesToMeters(21.75))
        .drivetrain(
            DCMotor.getKrakenX60Foc(1),
            DCMotor.getKrakenX44Foc(1),
            7.03,
            287.0 / 11.0,
            UnitConversions.inchesToMeters(4.0))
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
        new SwerveChassis(cfg, io, () -> now[0], () -> true, () -> teleop[0], new OvertureLoop())) {
      assertTrue(chassis.isBuiltInYawRateDampingEnabled());

      // Sustained +1.0 rad/s spin in teleop with zero commanded omega -> damped automatically.
      io.gyroOmegaRadPerSec = 1.0;
      for (int i = 0; i < 20; i++) {
        now[0] += 0.02;
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisVelocities());
        chassis.flushOutputs();
      }
      assertTrue(chassis.isYawRateDampingActive());
      assertTrue(chassis.getLastYawRateDampingOmegaRadPerSec() < -1.0);
      assertTrue(
          io.lastCommandedChassisSpeeds(cfg).omega < -0.5,
          "expected built-in damping to oppose sustained +1.0 rad/s spin");
      assertTrue(logSink.booleans.get("/Swerve/YawRateDamping/Active"));

      // Aiming modifier commands +2.0 rad/s -> built-in damping disarms cleanly.
      io.yaw = Rotation2d.fromDegrees(45.0);
      io.gyroOmegaRadPerSec = 2.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisVelocities());
      chassis.addSpeedModifier((desired, state) -> desired.omega = 2.0);
      chassis.flushOutputs();
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);

      // Aiming ends with robot stationary at +45 deg and slight residual gyro drift (0.12 rad/s)
      // -> stationary disarm keeps damping inactive so modules do not snap to +/-45 deg.
      io.gyroOmegaRadPerSec = 0.12;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisVelocities());
      chassis.flushOutputs();
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);
      assertEquals(0.0, io.lastCommandedChassisSpeeds(cfg).omega, 1e-6);

      // Autonomous mode -> built-in damping bypasses cleanly.
      teleop[0] = false;
      io.gyroOmegaRadPerSec = 1.0;
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisVelocities());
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
        chassis.setTargetSpeeds(new ChassisVelocities());
        chassis.flushOutputs();
      }
      assertFalse(chassis.isYawRateDampingActive());
      assertEquals(0.0, chassis.getLastYawRateDampingOmegaRadPerSec(), 1e-9);
    }
  }
}
