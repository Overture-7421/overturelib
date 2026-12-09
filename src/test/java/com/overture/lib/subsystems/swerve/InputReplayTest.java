// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.tunables.MockTunableBackend;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class InputReplayTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class SyntheticDriveIO implements DrivetrainIO {
    double dist = 0.0;
    double vel = 0.0;
    Rotation2d yaw = Rotation2d.kZero;
    double omega = 0.0;

    @Override
    public void readInputs(Inputs out) {
      out.odometrySamples.clear();
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i] = new SwerveModulePosition(dist, Rotation2d.kZero);
        out.moduleStates[i] = new SwerveModuleState(vel, Rotation2d.kZero);
        out.driveStatorCurrentsA[i] = 15.0;
        out.driveSupplyCurrentsA[i] = 8.0;
        out.driveVoltagesV[i] = 4.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = omega;
      out.pitchDegrees = 0.0;
      out.rollDegrees = 0.0;
      out.linearAccelRobot = new Translation2d(0.0, 0.0);
      out.batteryVoltageV = 12.1;
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {}

    @Override
    public void setVoltageDriveStraight(double volts) {}

    @Override
    public void updateConnectionAlerts() {}
  }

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
  void recordSaveLoadAndReplayReproducesPosesWithinOneMicron(@TempDir Path tempDir)
      throws IOException {
    SwerveChassisConfig cfg = testConfig();
    SyntheticDriveIO io = new SyntheticDriveIO();
    double[] now = {10.0};
    InputRecorder recorder = new InputRecorder();

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      chassis.setInputRecorder(recorder);
      for (int step = 0; step < 30; step++) {
        now[0] = 10.0 + step * 0.02;
        io.vel = 2.0;
        io.dist = step * 0.04;
        io.omega = 0.5;
        io.yaw = Rotation2d.fromRadians(step * 0.01);
        chassis.periodic();
        if (step == 10 || step == 20) {
          Pose2d est = chassis.getEstimatedPose();
          chassis.addVisionMeasurement(
              new VisionMeasurement(
                  new Pose2d(est.getX() + 0.08, est.getY() - 0.04, est.getRotation()),
                  now[0] - 0.01,
                  0,
                  new Transform2d(0.25, 0.0, Rotation2d.kZero),
                  2,
                  2.2,
                  0.05,
                  new Translation2d(est.getX() + 2.0, est.getY()),
                  true,
                  0.01,
                  1.0));
        }
        chassis.flushOutputs();
      }
    }

    Path file = tempDir.resolve("trace.csv");
    recorder.save(file);
    List<InputFrame> loaded = InputRecorder.load(file);
    assertEquals(30, loaded.size());

    List<Pose2d> replayed = SwerveChassis.replay(cfg, loaded);
    assertEquals(loaded.size(), replayed.size());
    for (int i = 0; i < loaded.size(); i++) {
      Pose2d expected = loaded.get(i).recordedPose();
      Pose2d actual = replayed.get(i);
      assertEquals(expected.getX(), actual.getX(), 1e-6, "X mismatch at frame " + i);
      assertEquals(expected.getY(), actual.getY(), 1e-6, "Y mismatch at frame " + i);
      assertEquals(
          expected.getRotation().getRadians(),
          actual.getRotation().getRadians(),
          1e-6,
          "Heading mismatch at frame " + i);
    }
  }

  @Test
  void replaysCommittedGoldenRecordingDeterministically() throws IOException {
    List<String> lines;
    try (InputStream in = getClass().getResourceAsStream("/swerve_replay_golden.csv")) {
      assertNotNull(in, "missing /swerve_replay_golden.csv resource");
      try (BufferedReader reader =
          new BufferedReader(new InputStreamReader(in, StandardCharsets.UTF_8))) {
        lines = reader.lines().toList();
      }
    }
    List<InputFrame> frames = InputRecorder.parseLines(lines);
    assertFalse(frames.isEmpty());
    List<Pose2d> replayed = SwerveChassis.replay(testConfig(), frames);
    assertEquals(frames.size(), replayed.size());
    for (int i = 0; i < frames.size(); i++) {
      Pose2d expected = frames.get(i).recordedPose();
      Pose2d actual = replayed.get(i);
      assertEquals(expected.getX(), actual.getX(), 1e-6, "Golden X mismatch at frame " + i);
      assertEquals(expected.getY(), actual.getY(), 1e-6, "Golden Y mismatch at frame " + i);
      assertEquals(
          expected.getRotation().getRadians(),
          actual.getRotation().getRadians(),
          1e-6,
          "Golden yaw mismatch at frame " + i);
    }
  }

  private static SwerveChassisConfig testConfig() {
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
            new ModuleWiring("Back Right", 6, 5, 10, 0.0))
        .build();
  }
}
