// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class CorridorAssistCommandTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class SimpleIO implements DrivetrainIO {
    Rotation2d yaw = Rotation2d.ZERO;
    ModuleCommand[] lastCommands;

    @Override
    public void readInputs(Inputs out) {
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i] = new SwerveModulePosition();
        out.moduleStates[i] = new SwerveModuleVelocity();
        out.driveStatorCurrentsA[i] = 0.0;
        out.driveSupplyCurrentsA[i] = 0.0;
        out.driveVoltagesV[i] = 0.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = 0.0;
      out.linearAccelRobot = new Translation2d();
      out.batteryVoltageV = 12.2;
      out.odometrySamples.clear();
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      lastCommands = commands;
    }

    @Override
    public void setVoltageDriveStraight(double volts) {}

    @Override
    public void updateConnectionAlerts() {}
  }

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
  void corridorMathProjectsCentersCapsSpeedAndPicksNearestBidirectionalHeading() {
    FieldCorridor lane =
        FieldCorridor.between(
            new Translation2d(4.0, 1.0), new Translation2d(6.0, 1.0), 0.50, 0.50, 2.5);

    // Inside lane, 0.30 m left of centerline (y = 1.30).
    CorridorMath.Projection inside = CorridorMath.project(new Translation2d(5.0, 1.30), lane);
    assertTrue(inside.inZone());
    assertEquals(1.0, inside.blendWeight(), 1e-9);
    assertEquals(0.30, inside.lateralErrorMeters(), 1e-9);

    CorridorMath.AssistedVelocity assisted =
        CorridorMath.applyAssistVelocity(4.0, 0.5, inside, 3.5, 2.0, lane.maxSpeedMps());
    assertTrue(assisted.vyMps() < -0.4, "expected centering -Y velocity, got " + assisted.vyMps());
    assertEquals(2.5, Math.hypot(assisted.vxMps(), assisted.vyMps()), 1e-6);

    // Bidirectional snap picks 180 deg when facing backwards (165 deg).
    Rotation2d snapRev = CorridorMath.selectSnapHeading(Rotation2d.fromDegrees(165.0), lane);
    assertEquals(180.0, Math.abs(snapRev.getDegrees()), 1e-6);
    Rotation2d snapFwd = CorridorMath.selectSnapHeading(Rotation2d.fromDegrees(-20.0), lane);
    assertEquals(0.0, snapFwd.getDegrees(), 1e-6);

    // Outside capture zone -> inactive, pass-through.
    CorridorMath.Projection far = CorridorMath.project(new Translation2d(1.0, 5.0), lane);
    assertFalse(far.inZone());
    CorridorMath.AssistedVelocity passthrough =
        CorridorMath.applyAssistVelocity(3.0, -1.0, far, 3.5, 2.0, lane.maxSpeedMps());
    assertEquals(3.0, passthrough.vxMps(), 1e-9);
    assertEquals(-1.0, passthrough.vyMps(), 1e-9);

    // Symmetry helpers.
    FieldCorridor mirrored = lane.mirroredAcrossWidth(8.0);
    assertEquals(7.0, mirrored.startMeters().getY(), 1e-9);
    FieldCorridor opp = lane.rotated180(16.5, 8.0);
    assertEquals(12.5, opp.startMeters().getX(), 1e-9);
    assertEquals(7.0, opp.startMeters().getY(), 1e-9);
  }

  @Test
  void commandActivatesInsideCorridorAndSteersBackToCenterline() {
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
    SimpleIO io = new SimpleIO();
    double[] now = {1.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      FieldCorridor lane =
          FieldCorridor.between(
              new Translation2d(4.0, 2.0), new Translation2d(6.0, 2.0), 0.50, 0.40, 2.0);
      CorridorAssistCommand cmd = chassis.corridorAssist(List.of(lane));
      assertTrue(cmd.getRequirements().isEmpty());

      // Outside lane -> inactive.
      chassis.resetPose(new Pose2d(1.0, 2.0, Rotation2d.ZERO));
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      cmd.execute();
      chassis.flushOutputs();
      assertFalse(cmd.isAssistActive());

      // Inside lane offset +0.25 m left, angled +15 deg -> centers right (-vy) and snaps heading
      // (-omega).
      io.yaw = Rotation2d.fromDegrees(15.0);
      chassis.resetPose(new Pose2d(5.0, 2.25, Rotation2d.fromDegrees(15.0)));
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      cmd.execute();
      chassis.flushOutputs();
      assertTrue(cmd.isAssistActive());
      assertEquals(0.25, cmd.getLateralErrorMeters(), 1e-6);

      SwerveDriveKinematics kin = new SwerveDriveKinematics(cfg.profile.moduleLocations());
      SwerveModuleVelocity[] targetStates = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        targetStates[i] = io.lastCommands[i].targetState();
      }
      ChassisVelocities robotCmd = kin.toChassisVelocities(targetStates);
      assertTrue(robotCmd.omega < -0.1, "expected heading snap back toward 0 deg");
    }
  }
}
