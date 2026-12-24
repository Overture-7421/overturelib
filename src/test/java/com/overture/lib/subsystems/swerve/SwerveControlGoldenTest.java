// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static com.overture.lib.testing.GoldenAssertions.assertMatchesGolden;
import static com.overture.lib.testing.GoldenAssertions.fmt;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.SwerveDodge.DodgeStep;
import com.overture.lib.subsystems.swerve.SwerveModule.ConditionedCommand;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Golden characterization tests for {@link SwerveDodge.Engine}, {@link HeadingController}, and
 * {@link SwerveModule#conditionCommand}.
 */
class SwerveControlGoldenTest {
  private static final double kTol = 1e-12;

  private static ChassisProfile shelbyProfile() {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.03886)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .turnGearRatio(287.0 / 11.0)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .turnMotor(DCMotor.getKrakenX44Foc(1))
        .statorCurrentLimitAmps(120.0)
        .supplyCurrentLimitAmps(60.0)
        .build();
  }

  @Test
  void swerveDodgeMatchesGoldenTrajectories() {
    ChassisProfile profile = shelbyProfile();
    List<String> rows = new ArrayList<>();
    rows.add("scenario,step,vx,vy,omega,rumble,active,finished");

    runDodgeScenario(rows, "full_arc", profile, new Translation2d(0.0, 0.95), 90, false);
    runDodgeScenario(rows, "mid_release", profile, new Translation2d(0.0, -0.70), 22, false);
    runDodgeScenario(rows, "chained_cut", profile, new Translation2d(0.0, 0.85), 90, true);

    assertMatchesGolden("swerve_dodge_golden.csv", rows, kTol);
  }

  private static void runDodgeScenario(
      List<String> rows,
      String name,
      ChassisProfile profile,
      Translation2d initialFlick,
      int holdSteps,
      boolean chainOpposite) {
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine engine = new SwerveDodge.Engine(profile.maxModuleSpeedMetersPerSec(), cfg);
    double dt = 0.02;
    Pose2d pose = new Pose2d(4.0, 4.0, Rotation2d.fromDegrees(20.0));
    ChassisSpeeds vel = new ChassisSpeeds(2.6, 0.4, 0.0);
    ChassisSpeeds driverDesired = new ChassisSpeeds(2.6, 0.4, 0.0);
    engine.start(pose.getRotation());

    for (int step = 0; step < 95; step++) {
      boolean hold = step < holdSteps;
      Translation2d stick = Translation2d.kZero;
      if (step < 5) {
        stick = initialFlick;
      } else if (chainOpposite && step >= 28 && step < 33) {
        stick = initialFlick.times(-0.85);
      }

      ChassisState state = new ChassisState(pose, vel, new ChassisAccels(), dt, 1.0 + step * dt);
      DodgeStep out = engine.step(driverDesired, stick, state, hold);
      if (step % 4 == 0 || out.finished()) {
        rows.add(
            String.join(
                ",",
                name,
                String.valueOf(step),
                fmt(out.speedsRobot().vxMetersPerSecond),
                fmt(out.speedsRobot().vyMetersPerSecond),
                fmt(out.speedsRobot().omegaRadiansPerSecond),
                fmt(out.rumbleIntensity()),
                String.valueOf(out.active()),
                String.valueOf(out.finished())));
      }
      if (out.finished()) {
        break;
      }

      // Advance synthetic pose along commanded speeds.
      ChassisSpeeds cmd = out.active() ? out.speedsRobot() : vel;
      double th = pose.getRotation().getRadians();
      double dx =
          (cmd.vxMetersPerSecond * Math.cos(th) - cmd.vyMetersPerSecond * Math.sin(th)) * dt;
      double dy =
          (cmd.vxMetersPerSecond * Math.sin(th) + cmd.vyMetersPerSecond * Math.cos(th)) * dt;
      pose =
          new Pose2d(
              pose.getX() + dx,
              pose.getY() + dy,
              new Rotation2d(th + cmd.omegaRadiansPerSecond * dt));
      vel = cmd;
    }
  }

  @Test
  void headingControllerAndModuleConditioningMatchGolden() {
    ChassisProfile profile = shelbyProfile();
    HeadingController ptos = HeadingController.fromProfile(profile);
    HeadingController manual = new HeadingController(6.5, 0.35, 9.0, Math.toRadians(1.0));

    List<String> rows = new ArrayList<>();
    rows.add("kind,case,v0,v1,v2,v3,v4,flag0,flag1");

    double[] errsDeg = {-175.0, -90.0, -25.0, -3.0, -0.4, 0.0, 0.8, 12.0, 60.0, 145.0};
    for (int i = 0; i < errsDeg.length; i++) {
      Pose2d pose = new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(10.0));
      Rotation2d target = Rotation2d.fromDegrees(10.0 + errsDeg[i]);
      double measOmega = (i % 3 == 1) ? 1.8 : ((i % 3 == 2) ? -2.2 : 0.0);
      double ffOmega = (i % 2 == 0) ? 0.8 : -0.4;
      double ffAlpha = (i % 3 == 0) ? 3.0 : -1.5;
      double mu = (i % 2 == 0) ? 1.15 : 0.70;
      ChassisState state =
          new ChassisState(
              pose,
              new ChassisSpeeds(i % 2 == 0 ? 3.2 : 0.4, 0.6, measOmega),
              new ChassisAccels(2.0, -1.5, 0.0),
              0.02,
              2.0);
      double outPtos = ptos.calculate(state, measOmega, target, ffOmega, ffAlpha, mu);
      double outManual = manual.calculate(pose.getRotation(), measOmega, target, ffOmega);
      rows.add(
          String.join(
              ",",
              "heading",
              "err_" + i,
              fmt(outPtos),
              fmt(outManual),
              fmt(errsDeg[i]),
              fmt(ffOmega),
              fmt(mu),
              "false",
              "false"));
    }

    // SwerveModule.conditionCommand golden cases.
    Object[][] modCases = {
      {"normal_aligned", 2.5, 5.0, 0.2, 1.5, 25.0, 1.2, 2.0, 2.0, false},
      {"flip_150deg", 2.0, 150.0, 0.5, 4.0, 40.0, 2.0, 0.5, 0.0, false},
      {"cos_60deg", 3.0, 60.0, -1.0, 3.0, 30.0, 1.5, 1.0, 0.0, false},
      {"deadband_idle", 0.01, 0.3, 0.01, 0.0, 0.5, 0.0, 0.02, 0.0, false},
      {"deadband_forced", 0.01, 0.3, 0.01, 0.0, 0.5, 0.0, 0.02, 0.0, true},
      {"high_ff_not_idle", 0.01, 0.1, 0.0, 0.0, 5.0, 0.3, 0.01, 0.0, false},
      {"moving_not_idle", 0.01, 0.1, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, false},
      {"exact_180_flip", 3.5, 180.0, 0.0, 2.0, 50.0, 2.5, -1.0, 0.0, false},
    };
    for (Object[] mc : modCases) {
      ModuleCommand cmd =
          new ModuleCommand(
              new SwerveModuleState((double) mc[1], Rotation2d.fromDegrees((double) mc[2])),
              (double) mc[3],
              (double) mc[4],
              (double) mc[5],
              (double) mc[6]);
      SwerveModuleState meas =
          new SwerveModuleState((double) mc[7], Rotation2d.fromDegrees((double) mc[8]));
      ConditionedCommand out = SwerveModule.conditionCommand(cmd, meas, 0.5, (boolean) mc[9]);
      rows.add(
          String.join(
              ",",
              "module",
              (String) mc[0],
              fmt(out.targetState().speedMetersPerSecond),
              fmt(out.targetState().angle.getRadians()),
              fmt(out.azimuthVelocityRps()),
              fmt(out.effectiveFeedforwardAmps()),
              fmt(out.effectiveFeedforwardVolts()),
              String.valueOf(out.holdTurnZeroVolts()),
              String.valueOf(out.idleDriveAtRest())));
    }

    assertMatchesGolden("swerve_control_golden.csv", rows, kTol);
  }
}
