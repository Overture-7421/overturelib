// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.DriveCommand;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class SwerveChassisOrchestrationTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;
  private OvertureLoop loop;

  private static SwerveChassisConfig buildConfig() {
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
    Preferences.removeAll();
    TunableRegistry.reset();
    tunableBackend = new MockTunableBackend();
    TunableRegistry.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
    loop = new OvertureLoop();
  }

  @AfterEach
  void tearDown() {
    loop.close();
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
    assertEquals(120.0, cfg.frontRight.driveStatorCurrentLimitAmps(), 1e-9);
    assertTrue(
        cfg.frontLeft.driveSlot1KP() >= 12.0 && cfg.frontLeft.driveSlot1KP() <= 18.0,
        "Expected backlash-stable driveSlot1KP in [12, 18] A/wheel_rps, got "
            + cfg.frontLeft.driveSlot1KP());

    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.withFeedforwardCurrentEcho();
    double[] clock = {1.0};
    AtomicBoolean enabled = new AtomicBoolean(true);

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], enabled::get, loop)) {
      clock[0] += 0.02;
      loop.executeCycle();
      assertEquals(1, io.closedLoopCalls());
      assertEquals(0.0, io.lastTargetStates()[0].velocity, 1e-9);
      assertTrue(io.lastActuatorCommands()[0].drive() instanceof DriveCommand.IdleBrake);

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
      loop.executeCycle();
      assertEquals(2, io.closedLoopCalls(), "Expected all 4 modules flushed on same tick");
      double slowedVel = io.lastTargetStates()[0].velocity;
      assertTrue(slowedVel > 0.0, "Expected forward wheel command, got " + slowedVel);
      assertTrue(
          io.lastActuatorCommands()[0].drive() instanceof DriveCommand.VelocityTorqueCurrent vtc
              && vtc.feedForwardAmps() > 0.0,
          "Expected positive grip-clamped ffAmps");

      slow.cancel();
      clock[0] += 0.02;
      loop.executeCycle();
      assertEquals(3, io.closedLoopCalls());
      assertTrue(
          io.lastTargetStates()[0].velocity > slowedVel,
          "Expected full speed command after slowMode expired: "
              + io.lastTargetStates()[0].velocity
              + " vs "
              + slowedVel);
    }
  }

  @Test
  void dodgeCommandRunsEndToEndThroughOvertureLoopWithoutClobberingTunables() {
    SwerveChassisConfig cfg = buildConfig();
    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.withFeedforwardCurrentEcho();
    double[] clock = {1.0};
    AtomicBoolean held = new AtomicBoolean(true);
    AtomicReference<Translation2d> flick = new AtomicReference<>(new Translation2d(0.0, 0.9));
    double[] lastRumble = {0.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true, loop)) {
      Command dodgeCmd1 = chassis.dodge(held::get, flick::get, r -> lastRumble[0] = r);
      Command dodgeCmd2 = chassis.dodge(held::get, flick::get, r -> {});
      assertNotNull(dodgeCmd2);

      Command drive =
          chassis.run(() -> chassis.setTargetSpeeds(new ChassisVelocities(2.0, 0.0, 0.0)));
      CommandScheduler.getInstance().schedule(drive);
      CommandScheduler.getInstance().schedule(dodgeCmd1);

      clock[0] += 0.02;
      loop.executeCycle();
      assertTrue(
          Boolean.TRUE.equals(logSink.booleans.get("/Swerve/Chassis/Dodge/Active")),
          "Expected dodge arc active and logged through LogSink");
      assertTrue(lastRumble[0] > 0.0, "Expected haptic rumble while dodge arc is active");

      held.set(false);
      clock[0] += 0.02;
      loop.executeCycle();
      assertFalse(CommandScheduler.getInstance().isScheduled(dodgeCmd1));
      assertEquals(0.0, lastRumble[0], 1e-9);
      assertEquals(Boolean.FALSE, logSink.booleans.get("/Swerve/Chassis/Dodge/Active"));
    }
  }

  @Test
  void aimAtPointProducesLeadingOmegaThroughSharedTargetingMath() {
    SwerveChassisConfig cfg = buildConfig();
    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.withFeedforwardCurrentEcho();
    double[] clock = {1.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true, loop)) {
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
      loop.executeCycle();

      ChassisVelocities desiredLogged =
          (ChassisVelocities) logSink.structs.get("/Swerve/Chassis/DesiredSpeeds");
      assertNotNull(desiredLogged);
      assertTrue(
          desiredLogged.omega < -0.1,
          "Expected negative (CW) leading omega while strafing left past target, got "
              + desiredLogged.omega);
    }
  }

  @Test
  void periodicOdometryAttachesImuToLastDrainedSampleAndFiltersMeasuredAccelSpike() {
    SwerveChassisConfig cfg = buildConfig();
    InMemoryDrivetrainIO io = new InMemoryDrivetrainIO();
    double[] clock = {1.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true, loop)) {
      // Queue 4 high-rate samples with NaN IMU accel; io.linearAccelRobot carries the 50 Hz accel.
      clock[0] = 1.02;
      io.linearAccelRobot = new Translation2d(0.0, 0.0);
      double dist = 0.0;
      for (int i = 1; i <= 4; i++) {
        double ts = 1.0 + i * 0.004;
        dist += 1.0 * 0.004;
        org.wpilib.math.kinematics.SwerveModulePosition[] pos = {
          new org.wpilib.math.kinematics.SwerveModulePosition(dist, Rotation2d.ZERO),
          new org.wpilib.math.kinematics.SwerveModulePosition(dist, Rotation2d.ZERO),
          new org.wpilib.math.kinematics.SwerveModulePosition(dist, Rotation2d.ZERO),
          new org.wpilib.math.kinematics.SwerveModulePosition(dist, Rotation2d.ZERO)
        };
        io.queuedSamples.add(
            new OdometrySample(
                ts, Rotation2d.ZERO, pos, Double.NaN, Double.NaN, 0.0, 0.0, null, 0.0));
      }
      io.setUniformStraightMotion(dist, 1.0);
      loop.executeCycle();
      // Exactly the 4 drained samples should be applied (no extra uncompensated nowSeconds
      // sample).
      assertEquals(
          4.0, logSink.doubles.get("/Swerve/Chassis/PoseEstimator/OdometrySamplesPerLoop"), 1e-9);

      // Inject a single-tick 4.0 m/s speed spike (raw accel clamped to 25 m/s^2 by ChassisAccels)
      // and verify low-pass filtering further attenuates it before ShotSolver / callers see it.
      clock[0] = 1.04;
      io.setUniformStraightMotion(dist + 0.02, 5.0);
      loop.executeCycle();
      double filteredAx = chassis.getCurrentAccels().axMetersPerSecondSquared;
      assertTrue(
          filteredAx > 1.0 && filteredAx < 15.0,
          "Expected single-tick clamped 25 m/s^2 spike to be low-pass filtered, got " + filteredAx);
    }
  }

  @Test
  void resetHeadingCommandFollowsWpiLib2027AllianceDirections() {
    SwerveChassisConfig cfg = buildConfig();
    InMemoryDrivetrainIO io = new InMemoryDrivetrainIO();
    double[] clock = {1.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> clock[0], () -> true, loop)) {
      Command reset = chassis.resetHeadingCommand();
      try {
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        reset.initialize();
        reset.execute();
        reset.end(false);
        assertEquals(
            180.0,
            Math.abs(chassis.getEstimatedPose().getRotation().getDegrees()),
            1e-6,
            "Blue driver faces -X (180 deg) under WPILib 2027");

        DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
        DriverStationSim.notifyNewData();
        reset.initialize();
        reset.execute();
        reset.end(false);
        assertEquals(
            0.0,
            chassis.getEstimatedPose().getRotation().getDegrees(),
            1e-6,
            "Red driver faces +X (0 deg) under WPILib 2027");
      } finally {
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.notifyNewData();
      }
    }
  }
}
