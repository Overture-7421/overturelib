// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpoint;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpointGenerator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.Test;

class HeadingControllerTest {
  private static ChassisProfile shelbyProfile(double massKg) {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(massKg)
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
  void wrapsAcrossPiBoundaryShortestPath() {
    HeadingController ctrl = HeadingController.fromProfile(shelbyProfile(68.0));
    double out = ctrl.calculate(Rotation2d.fromDegrees(175), 0.0, Rotation2d.fromDegrees(-175));
    // Shortest turn from +175 to -175 is +10 degrees (CCW positive)
    assertTrue(out > 0.0, "Expected positive CCW omega across +/-180 deg, got " + out);
  }

  @Test
  void zeroesInsideToleranceWhenStationaryTarget() {
    HeadingController ctrl = new HeadingController(6.0, 0.3, 9.0, Math.toRadians(1.0));
    double out = ctrl.calculate(Rotation2d.fromDegrees(0.4), 0.0, Rotation2d.fromDegrees(0.0), 0.0);
    assertEquals(0.0, out, 1e-9);
  }

  @Test
  void preservesTargetOmegaFeedforwardWhenTrackingMovingTarget() {
    HeadingController ctrl = HeadingController.fromProfile(shelbyProfile(68.0));
    double out = ctrl.calculate(Rotation2d.kZero, 1.5, Rotation2d.kZero, 1.5);
    assertEquals(1.5, out, 1e-6);
  }

  @Test
  void physicsDerivedPtosDeratesSpinUnderLowGripAndFastTranslation() {
    ChassisProfile profile = shelbyProfile(68.0);
    HeadingController ctrl = HeadingController.fromProfile(profile);
    Pose2d pose = new Pose2d(2.0, 2.0, Rotation2d.kZero);
    Rotation2d target = Rotation2d.fromDegrees(60.0);

    ChassisState plantedHighGrip =
        new ChassisState(pose, new ChassisSpeeds(), new ChassisAccels(), 0.02, 0.0);
    ChassisState sprintingLowGrip =
        new ChassisState(
            pose, new ChassisSpeeds(3.8, 0.0, 0.0), new ChassisAccels(4.0, 3.0, 0.0), 0.02, 0.0);

    double cmdHigh = ctrl.calculate(plantedHighGrip, 0.0, target, 0.0, 0.0, 1.15);
    double cmdLow = ctrl.calculate(sprintingLowGrip, 0.0, target, 0.0, 0.0, 0.45);
    assertTrue(
        cmdLow < cmdHigh - 1.5,
        "Expected lower braking velocity command under low grip + sprint: low="
            + cmdLow
            + " vs high="
            + cmdHigh);
  }

  @Test
  void physicsDerivedPtosSnaps120DegreesSmoothlyWithoutOvershootOrChatter() {
    ChassisProfile profile = shelbyProfile(68.04);
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    HeadingController ctrl = HeadingController.fromProfile(profile);

    Pose2d pose = new Pose2d(2.0, 2.0, Rotation2d.kZero);
    Rotation2d target = Rotation2d.fromDegrees(120.0);
    SwerveSetpoint sp =
        SwerveSetpoint.stationary(
            new Rotation2d[] {
              Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero
            },
            profile.massKg());

    double dt = 0.02;
    double settleSeconds = 5.0;
    double maxHeadingDeg = 0.0;
    int omegaSignFlips = 0;
    int prevSign = 0;

    for (int i = 0; i < 100; i++) {
      ChassisState state =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, i * dt);
      double omegaCmd =
          ctrl.calculate(state, sp.chassisSpeeds.omegaRadiansPerSecond, target, 0.0, 0.0, 1.0);
      sp = gen.generate(sp, new ChassisSpeeds(0.0, 0.0, omegaCmd), dt, 12.0, 1.0, 120.0, null);
      double omegaActual = kin.toChassisSpeeds(sp.moduleStates).omegaRadiansPerSecond;
      pose =
          new Pose2d(
              pose.getTranslation(),
              pose.getRotation().plus(Rotation2d.fromRadians(omegaActual * dt)));
      double deg = pose.getRotation().getDegrees();
      maxHeadingDeg = Math.max(maxHeadingDeg, deg);
      if (Math.abs(120.0 - deg) > 0.5 && Math.abs(omegaActual) > 0.20) {
        int s = omegaActual > 0 ? 1 : -1;
        if (prevSign != 0 && s != prevSign) {
          omegaSignFlips++;
        }
        prevSign = s;
      }
      if (settleSeconds > 4.0 && Math.abs(120.0 - deg) < 1.0 && Math.abs(omegaActual) < 0.25) {
        settleSeconds = (i + 1) * dt;
      }
    }

    assertTrue(settleSeconds < 0.85, "Expected <0.85s 120-deg settle, got " + settleSeconds);
    assertTrue(maxHeadingDeg < 120.5, "Expected <0.5 deg overshoot, got max=" + maxHeadingDeg);
    assertEquals(0, omegaSignFlips, "Expected zero omega sign reversals before settling");
  }
}
