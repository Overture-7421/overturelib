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

class DriveToPoseCommandTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class KinematicSimIO implements DrivetrainIO {
    final SwerveDriveKinematics kinematics;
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
    Rotation2d yaw = Rotation2d.ZERO;
    double gyroOmega = 0.0;

    KinematicSimIO(SwerveChassisConfig config) {
      this.kinematics = new SwerveDriveKinematics(config.profile.moduleLocations());
    }

    @Override
    public void readInputs(Inputs out) {
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i].distance = positions[i].distance;
        out.modulePositions[i].angle = positions[i].angle;
        out.moduleStates[i].velocity = states[i].velocity;
        out.moduleStates[i].angle = states[i].angle;
        out.driveStatorCurrentsA[i] = 0.0;
        out.driveSupplyCurrentsA[i] = 0.0;
        out.driveVoltagesV[i] = 0.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = gyroOmega;
      out.linearAccelRobot = new Translation2d();
      out.batteryVoltageV = 12.4;
      out.odometrySamples.clear();
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      for (int i = 0; i < 4; i++) {
        states[i] =
            new SwerveModuleVelocity(
                commands[i].targetState().velocity, commands[i].targetState().angle);
      }
    }

    void advance(double dtSeconds) {
      ChassisVelocities speeds = kinematics.toChassisVelocities(states);
      for (int i = 0; i < 4; i++) {
        positions[i] =
            new SwerveModulePosition(
                positions[i].distance + states[i].velocity * dtSeconds, states[i].angle);
      }
      gyroOmega = speeds.omega;
      yaw = yaw.plus(Rotation2d.fromRadians(speeds.omega * dtSeconds));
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
  void ptosProfileIsContinuousAndRespectsDeadbandAndFfScaling() {
    double kP = 4.0;
    double decel = 4.0;
    double eLinear = decel / (kP * kP);
    double vBelow = PoseProfileMath.ptosApproachSpeedMps(eLinear - 1e-6, 4.0, decel, kP, 0.005);
    double vAbove = PoseProfileMath.ptosApproachSpeedMps(eLinear + 1e-6, 4.0, decel, kP, 0.005);
    assertEquals(vBelow, vAbove, 1e-4);
    assertEquals(0.0, PoseProfileMath.ptosApproachSpeedMps(0.004, 4.0, decel, kP, 0.005), 1e-9);
    assertEquals(4.0, PoseProfileMath.ptosApproachSpeedMps(10.0, 4.0, decel, kP, 0.005), 1e-9);

    assertEquals(0.0, PoseProfileMath.ffScale(0.05, 0.10, 0.80), 1e-9);
    assertEquals(0.5, PoseProfileMath.ffScale(0.45, 0.10, 0.80), 1e-9);
    assertEquals(1.0, PoseProfileMath.ffScale(1.20, 0.10, 0.80), 1e-9);
  }

  @Test
  void convergesToTargetPoseWithoutOvershootAndHonorsAccelLimit() {
    SwerveChassisConfig config = testConfig();
    KinematicSimIO io = new KinematicSimIO(config);
    double[] now = {1.0};
    try (SwerveChassis chassis = new SwerveChassis(config, io, () -> now[0], () -> true)) {
      Pose2d goal = new Pose2d(2.5, -1.2, Rotation2d.fromDegrees(90.0));
      DriveToPoseCommand.Constraints constraints =
          DriveToPoseCommand.Constraints.of(3.0, 3.5)
              .withTolerances(0.025, Rotation2d.fromDegrees(1.5));
      DriveToPoseCommand cmd =
          new DriveToPoseCommand(
              chassis, () -> goal, ChassisVelocities::new, constraints, () -> now[0]);

      chassis.periodic();
      cmd.initialize();
      assertFalse(cmd.atGoal());

      double maxX = 0.0;
      double prevSpeed = 0.0;
      for (int step = 0; step < 250; step++) {
        now[0] += 0.02;
        io.advance(0.02);
        chassis.periodic();
        cmd.execute();
        chassis.flushOutputs();

        Pose2d est = chassis.getEstimatedPose();
        maxX = Math.max(maxX, est.getX());
        ChassisVelocities sp = chassis.getCurrentSpeeds();
        double speed = Math.hypot(sp.vx, sp.vy);
        if (step > 0 && speed > prevSpeed) {
          assertTrue(
              (speed - prevSpeed) / 0.02 <= constraints.maxAccelMps2() + 0.6,
              "upward accel exceeded constraint");
        }
        prevSpeed = speed;
      }

      assertTrue(cmd.atGoal(), "expected atGoal after 5s, dist=" + cmd.getDistanceToTargetMeters());
      assertTrue(cmd.withinTolerance(0.03, Rotation2d.fromDegrees(1.5)));
      assertTrue(maxX <= goal.getX() + 0.03, "overshot goal X: maxX=" + maxX);
      assertTrue(logSink.booleans.get("/Swerve/DriveToPose/AtGoal"));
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
        .massKg(55.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.25))
        .currentLimitsAmps(120.0, 60.0)
        .modules(
            new ModuleWiring("Front Left", 4, 3, 12, 0.0),
            new ModuleWiring("Front Right", 8, 7, 11, 0.0),
            new ModuleWiring("Back Left", 2, 1, 9, 0.0),
            new ModuleWiring("Back Right", 6, 5, 10, 0.0))
        .build();
  }
}
