// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class DriveToPoseCommandTest {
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

    // 100 Hz stale mid-tick velocity must never pull the profile backward, while wall stalls
    // (measured == 0) must still hold without winding up.
    assertEquals(0.08, PoseProfileMath.stepApproachSpeed(0.0, 0.0, 3.0, 4.0, 0.02), 1e-9);
    assertEquals(0.08, PoseProfileMath.stepApproachSpeed(0.08, 0.0, 3.0, 4.0, 0.02), 1e-9);
    assertEquals(0.445, PoseProfileMath.stepApproachSpeed(0.445, 0.332, 3.5, 5.65, 0.01), 1e-9);
  }

  @Test
  void convergesToTargetPoseWithoutOvershootAndHonorsAccelLimit() {
    SwerveChassisConfig config = testConfig();
    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.kinematic(config);
    io.batteryVoltageV = 12.4;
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
          double accel = (speed - prevSpeed) / 0.02;
          assertTrue(
              accel <= constraints.maxAccelMps2() + 0.6,
              "upward accel exceeded constraint at step="
                  + step
                  + " prev="
                  + prevSpeed
                  + " speed="
                  + speed
                  + " accel="
                  + accel);
        }
        prevSpeed = speed;
      }

      assertTrue(cmd.atGoal(), "expected atGoal after 5s, dist=" + cmd.getDistanceToTargetMeters());
      assertTrue(cmd.withinTolerance(0.03, Rotation2d.fromDegrees(1.5)));
      assertTrue(maxX <= goal.getX() + 0.03, "overshot goal X: maxX=" + maxX);
      assertTrue(logSink.booleans.get("/Swerve/DriveToPose/AtGoal"));
    }
  }

  @Test
  void aimAtMovingTargetWithOffCenterRearShooterDoesNotTwitch() {
    SwerveChassisConfig config = testConfig();
    InMemoryDrivetrainIO io = InMemoryDrivetrainIO.kinematic(config);
    io.batteryVoltageV = 12.4;
    double[] now = {1.0};
    try (SwerveChassis chassis = new SwerveChassis(config, io, () -> now[0], () -> true)) {
      chassis.resetPose(new Pose2d(2.55, 4.30, Rotation2d.fromDegrees(165.0)));
      com.overture.lib.math.ShotSolver solver =
          new com.overture.lib.math.ShotSolver(
              new com.overture.lib.math.InterpolatingTable(1.0, 1.06, 5.0, 1.08),
              new org.wpilib.math.geometry.Translation2d(-0.30, 0.0),
              Rotation2d.PI,
              0.02);
      AimAtMovingTargetCommand aim =
          chassis.aimAtMovingTarget(
              solver, () -> new org.wpilib.math.geometry.Translation2d(4.626, 4.035));
      aim.initialize();

      int signFlips = 0;
      int prevSign = 0;
      for (int i = 0; i < 40; i++) {
        now[0] += 0.02;
        io.advance(0.02);
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisVelocities());
        aim.execute();
        chassis.flushOutputs();
        double om = chassis.getCurrentSpeeds().omega;
        if (Math.abs(om) > 0.08) {
          int s = om > 0 ? 1 : -1;
          if (prevSign != 0 && s != prevSign) {
            signFlips++;
          }
          prevSign = s;
        }
      }
      assertEquals(0, signFlips, "Off-center fixed shooter twitched while aiming");
      assertTrue(aim.isWithinMissRadius(0.05), "Expected settled aim within 5 cm miss radius");

      // Re-scheduling aim after release must clear any stale ShotSolution so tick 0 never fires
      // on the previous pose's solution.
      aim.end(true);
      assertEquals(null, aim.getLatestSolution());
      assertFalse(aim.isWithinMissRadius(1.0));
      aim.initialize();
      assertEquals(null, aim.getLatestSolution());
    }
  }

  private static SwerveChassisConfig testConfig() {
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
