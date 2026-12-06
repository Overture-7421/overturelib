// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class SwerveChassisOrchestrationTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class FakeDrivetrainIO implements DrivetrainIO {
    final SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    final SwerveModuleVelocity[] states = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };
    final SwerveModuleVelocity[] lastCommanded = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };
    final double[] lastTorqueAmps = new double[4];
    int commandBatchCalls = 0;
    boolean lastForceAngleAndBrake = false;
    Rotation2d yaw = Rotation2d.ZERO;
    double gyroOmega = 0.0;
    Translation2d linearAccel = new Translation2d(0.0, 0.0);
    double batteryV = 12.2;

    @Override
    public void readInputs(Inputs out) {
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i].distance = positions[i].distance;
        out.modulePositions[i].angle = positions[i].angle;
        out.moduleStates[i].velocity = states[i].velocity;
        out.moduleStates[i].angle = states[i].angle;
        out.driveStatorCurrentsA[i] = lastTorqueAmps[i];
        out.driveSupplyCurrentsA[i] = Math.abs(lastTorqueAmps[i]) * 0.25;
        out.driveVoltagesV[i] = 0.0;
        out.driveClosedLoopFeedForward[i] = lastTorqueAmps[i];
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = gyroOmega;
      out.linearAccelRobot = linearAccel;
      out.batteryVoltageV = batteryV;
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      for (int i = 0; i < 4; i++) {
        lastCommanded[i] = commands[i].targetState();
        lastTorqueAmps[i] = commands[i].feedforwardStatorAmps();
      }
      lastForceAngleAndBrake = forceAngleAndBrake;
      commandBatchCalls++;
    }

    @Override
    public void setVoltageDriveStraight(double volts) {}

    @Override
    public void updateConnectionAlerts() {}
  }

  private static SwerveChassisConfig buildConfig() {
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
        .massKg(68.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .currentLimitsAmps(120.0, 60.0)
        .modules(
            new ModuleWiring("Front Left", 4, 3, 12, -0.14),
            new ModuleWiring("Front Right", 8, 7, 11, 0.11),
            new ModuleWiring("Back Left", 2, 1, 9, -0.03),
            new ModuleWiring("Back Right", 6, 5, 10, 0.37))
        .build();
  }

  @BeforeEach
  void setUp() {
    HAL.initialize();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    OvertureLoop.clearPostFlushes();
    Preferences.removeAll();
    TunableRegistry.reset();
    tunableBackend = new MockTunableBackend();
    TunableRegistry.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    OvertureLoop.clearPostFlushes();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    Preferences.removeAll();
    TunableRegistry.reset();
    Logging.resetSink();
  }

  @Test
  void overtureLoopFlushesCommandedIntentOnSameTickAndPublishesFullTelemetry() {
    SwerveChassisConfig cfg = buildConfig();
    assertEquals(7.03, cfg.frontLeft.driveGearRatio(), 1e-9);
    assertEquals(120.0, cfg.frontRight.driveMotorConfig().CurrentLimits.StatorCurrentLimit, 1e-9);
    assertTrue(
        cfg.frontLeft.driveMotorConfig().Slot1.kP >= 12.0
            && cfg.frontLeft.driveMotorConfig().Slot1.kP <= 18.0,
        "Expected backlash-stable Slot1.kP in [12, 18] A/wheel_rps, got "
            + cfg.frontLeft.driveMotorConfig().Slot1.kP);
    assertEquals(1.0, cfg.frontLeft.driveMotorConfig().TorqueCurrent.TorqueNeutralDeadband, 1e-9);

    FakeDrivetrainIO io = new FakeDrivetrainIO();
    double[] clock = {1.0};
    AtomicBoolean enabled = new AtomicBoolean(true);

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], enabled::get)) {
      clock[0] += 0.02;
      OvertureLoop.run();
      assertEquals(1, io.commandBatchCalls);
      assertEquals(0.0, io.lastCommanded[0].velocity, 1e-9);
      assertEquals(0.0, io.lastTorqueAmps[0], 1e-9);

      assertNotNull(logSink.structs.get("/Swerve/Chassis/Pose"));
      assertTrue(logSink.doubles.containsKey("/Swerve/Chassis/PoseEstimator/SlipMagnitude"));
      assertTrue(logSink.doubles.containsKey("/Swerve/Chassis/PoseEstimator/AcceptedVisionFrames"));
      assertTrue(logSink.doubles.containsKey("/Swerve/Chassis/PoseEstimator/RejectedVisionFrames"));
      assertTrue(logSink.doubles.containsKey("/Swerve/Chassis/Dynamics/EstimatedMu"));

      Command drive =
          chassis.run(() -> chassis.setTargetSpeeds(new ChassisVelocities(2.0, 0.0, 0.0)));
      Command slow = chassis.scaleSpeed(0.5);
      CommandScheduler.getInstance().schedule(drive);
      CommandScheduler.getInstance().schedule(slow);

      clock[0] += 0.02;
      OvertureLoop.run();
      assertEquals(2, io.commandBatchCalls, "Expected all 4 modules flushed on same tick");
      double slowedVel = io.lastCommanded[0].velocity;
      assertTrue(slowedVel > 0.0, "Expected forward wheel command, got " + slowedVel);
      assertTrue(io.lastTorqueAmps[0] > 0.0, "Expected positive grip-clamped ffAmps");

      slow.cancel();
      clock[0] += 0.02;
      OvertureLoop.run();
      assertEquals(3, io.commandBatchCalls);
      assertTrue(
          io.lastCommanded[0].velocity > slowedVel,
          "Expected full speed command after slowMode expired: "
              + io.lastCommanded[0].velocity
              + " vs "
              + slowedVel);
    }
  }

  @Test
  void dodgeCommandRunsEndToEndThroughOvertureLoopWithoutClobberingTunables() {
    SwerveChassisConfig cfg = buildConfig();
    FakeDrivetrainIO io = new FakeDrivetrainIO();
    double[] clock = {1.0};
    AtomicBoolean held = new AtomicBoolean(true);
    AtomicReference<Translation2d> flick = new AtomicReference<>(new Translation2d(0.0, 0.9));
    double[] lastRumble = {0.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true)) {
      Command dodgeCmd1 = chassis.dodge(held::get, flick::get, r -> lastRumble[0] = r);
      Command dodgeCmd2 = chassis.dodge(held::get, flick::get, r -> {});
      assertNotNull(dodgeCmd2);

      Command drive =
          chassis.run(() -> chassis.setTargetSpeeds(new ChassisVelocities(2.0, 0.0, 0.0)));
      CommandScheduler.getInstance().schedule(drive);
      CommandScheduler.getInstance().schedule(dodgeCmd1);

      clock[0] += 0.02;
      OvertureLoop.run();
      assertTrue(
          Boolean.TRUE.equals(logSink.booleans.get("/Swerve/Chassis/Dodge/Active")),
          "Expected dodge arc active and logged through LogSink");
      assertTrue(lastRumble[0] > 0.0, "Expected haptic rumble while dodge arc is active");

      held.set(false);
      clock[0] += 0.02;
      OvertureLoop.run();
      assertFalse(CommandScheduler.getInstance().isScheduled(dodgeCmd1));
      assertEquals(0.0, lastRumble[0], 1e-9);
      assertEquals(Boolean.FALSE, logSink.booleans.get("/Swerve/Chassis/Dodge/Active"));
    }
  }

  @Test
  void aimAtPointProducesLeadingOmegaThroughSharedTargetingMath() {
    SwerveChassisConfig cfg = buildConfig();
    FakeDrivetrainIO io = new FakeDrivetrainIO();
    double[] clock = {1.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true)) {
      chassis.resetPose(new Pose2d(0.0, 0.0, Rotation2d.ZERO));
      for (int i = 0; i < 4; i++) {
        io.states[i] = new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(90.0));
      }
      Command drive =
          chassis.run(() -> chassis.setTargetSpeeds(new ChassisVelocities(0.0, 2.0, 0.0)));
      Command aim = chassis.aimAtPoint(() -> new Translation2d(4.0, 0.0));
      CommandScheduler.getInstance().schedule(drive);
      CommandScheduler.getInstance().schedule(aim);

      clock[0] += 0.02;
      OvertureLoop.run();

      ChassisVelocities desiredLogged =
          (ChassisVelocities) logSink.structs.get("/Swerve/Chassis/DesiredSpeeds");
      assertNotNull(desiredLogged);
      assertTrue(
          desiredLogged.omega < -0.1,
          "Expected negative (CW) leading omega while strafing left past target, got "
              + desiredLogged.omega);
    }
  }
}
