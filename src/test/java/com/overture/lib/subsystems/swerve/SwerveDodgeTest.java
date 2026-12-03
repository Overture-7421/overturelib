// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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

class SwerveDodgeTest {
  private static final double kTx = Units.inchesToMeters(11.125);
  private static final double kTy = Units.inchesToMeters(10.875);

  private static ChassisProfile shelbyProfile() {
    return ChassisProfile.builder()
        .massKg(68.03886)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .moduleLocations(
            new Translation2d(kTx, kTy),
            new Translation2d(kTx, -kTy),
            new Translation2d(-kTx, kTy),
            new Translation2d(-kTx, -kTy))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .turnGearRatio(287.0 / 11.0)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .turnMotor(DCMotor.getKrakenX44Foc(1))
        .statorCurrentLimitAmps(120.0)
        .supplyCurrentLimitAmps(60.0)
        .build();
  }

  private static Pose2d integrateTwist(Pose2d pose, double dx, double dy, double dtheta) {
    double s = Math.abs(dtheta) < 1e-9 ? 1.0 - (dtheta * dtheta) / 6.0 : Math.sin(dtheta) / dtheta;
    double c = Math.abs(dtheta) < 1e-9 ? 0.5 * dtheta : (1.0 - Math.cos(dtheta)) / dtheta;
    Translation2d localDelta = new Translation2d(dx * s - dy * c, dx * c + dy * s);
    return new Pose2d(
        pose.getTranslation().plus(localDelta.rotateBy(pose.getRotation())),
        pose.getRotation().plus(new Rotation2d(dtheta)));
  }

  private record SimResult(
      Pose2d finalPose,
      double maxLateralOffsetMeters,
      double minObstacleDistMeters,
      double totalRotationDeg,
      double peakRumble,
      int stepsToFinish) {}

  /**
   * Simulates: driving +X at {@code initialSpeedMps}, pressing RB at step 0, centering the stick to
   * {@code 0} for 2 ticks (40 ms), then flicking at {@code flickAngleDeg} with normalized magnitude
   * {@code flickFraction} while holding RB for {@code rbHoldSteps}.
   */
  private static SimResult simulateZeroToFlick(
      Rotation2d startHeading,
      double flickAngleDeg,
      double flickFraction,
      int rbHoldSteps,
      double initialSpeedMps,
      double startY) {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    double dt = 0.02;
    Pose2d pose = new Pose2d(2.0, startY, startHeading);
    ChassisSpeeds initRobotVel =
        ChassisSpeeds.fromFieldRelativeSpeeds(initialSpeedMps, 0.0, 0.0, startHeading);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initRobotVel,
            kin.toSwerveModuleStates(initRobotVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    Translation2d defenderCenter = new Translation2d(3.60, startY);
    dodge.start(pose.getRotation());

    double maxLat = 0.0;
    double minObsDist = Double.POSITIVE_INFINITY;
    double unwrappedYaw = 0.0;
    Rotation2d prevRot = pose.getRotation();
    double peakRumble = 0.0;
    int finishedStep = -1;

    double flickRad = Units.degreesToRadians(flickAngleDeg);
    double maxSpd = profile.maxModuleSpeedMetersPerSec();

    for (int step = 0; step < 65; step++) {
      boolean rbHeld = step < rbHoldSteps;
      ChassisSpeeds driverField;
      if (step < 2) {
        driverField = new ChassisSpeeds();
      } else if (step < 5) {
        double mag = maxSpd * flickFraction;
        driverField = new ChassisSpeeds(mag * Math.cos(flickRad), mag * Math.sin(flickRad), 0.0);
      } else if (!dodge.isFinished() && rbHeld) {
        driverField = new ChassisSpeeds();
      } else {
        driverField = new ChassisSpeeds(maxSpd, 0.0, 0.0);
      }

      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(driverField, pose.getRotation());
      ChassisState state =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);

      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, state, rbHeld);
      peakRumble = Math.max(peakRumble, ds.rumbleIntensity());
      if (ds.finished() && finishedStep < 0) {
        finishedStep = step;
      }

      Translation2d cor = ds.centerOfRotationRobot();
      ChassisSpeeds desiredCenter =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();

      sp = gen.generate(sp, desiredCenter, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      pose =
          integrateTwist(
              pose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);

      unwrappedYaw += pose.getRotation().minus(prevRot).getRadians();
      prevRot = pose.getRotation();
      maxLat = Math.max(maxLat, Math.abs(pose.getY() - startY));
      minObsDist = Math.min(minObsDist, pose.getTranslation().getDistance(defenderCenter));
    }

    return new SimResult(
        pose,
        maxLat,
        minObsDist,
        Math.abs(Units.radiansToDegrees(unwrappedYaw)),
        peakRumble,
        finishedStep);
  }

  @Test
  void holdingRbWithoutCenteringStickPassesNormalDrivingThroughUntouched() {
    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    Pose2d pose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
    ChassisSpeeds driving = new ChassisSpeeds(3.5, 1.2, 0.5);
    dodge.start(pose.getRotation());

    for (int step = 0; step < 25; step++) {
      ChassisState st = new ChassisState(pose, driving, new ChassisAccels(), 0.02, step * 0.02);
      SwerveDodge.DodgeStep ds = dodge.step(driving, st, true);
      assertEquals(SwerveDodge.Archetype.NONE, ds.archetype());
      assertFalse(ds.finished());
      assertEquals(0.0, ds.centerOfRotationRobot().getNorm(), 1e-9);
      assertEquals(0.0, ds.rumbleIntensity(), 1e-9);
      assertEquals(driving.vxMetersPerSecond, ds.fulcrumSpeedsRobot().vxMetersPerSecond, 1e-9);
      assertEquals(driving.vyMetersPerSecond, ds.fulcrumSpeedsRobot().vyMetersPerSecond, 1e-9);
      assertEquals(
          driving.omegaRadiansPerSecond, ds.fulcrumSpeedsRobot().omegaRadiansPerSecond, 1e-9);
    }
  }

  @Test
  void zeroToFlickTriggersMatadorCutAndClearsDeadAheadDefender() {
    SimResult res = simulateZeroToFlick(Rotation2d.kZero, 90.0, 1.0, 65, 3.6, 4.035);

    assertTrue(
        res.maxLateralOffsetMeters() > 0.80,
        "Expected >0.80m lateral Matador vault around defender, got "
            + res.maxLateralOffsetMeters());
    assertTrue(
        res.minObstacleDistMeters() > 0.72,
        "Expected safe clearance past dead-ahead defender, got " + res.minObstacleDistMeters());
    assertTrue(
        res.totalRotationDeg() > 125.0 && res.totalRotationDeg() < 175.0,
        "Expected bounded ~135 deg wrap without 360 overspin, got " + res.totalRotationDeg());
    assertEquals(0.85, res.peakRumble(), 1e-6);
    assertTrue(res.stepsToFinish() > 10 && res.stepsToFinish() < 48);
  }

  @Test
  void flickMagnitudeScalesArcSweepSmoothlyFromShortCutToFullWrap() {
    SimResult lightFlick = simulateZeroToFlick(Rotation2d.kZero, 90.0, 0.25, 65, 3.6, 4.035);
    SimResult mediumFlick = simulateZeroToFlick(Rotation2d.kZero, 90.0, 0.58, 65, 3.6, 4.035);
    SimResult fullFlick = simulateZeroToFlick(Rotation2d.kZero, 90.0, 1.00, 65, 3.6, 4.035);

    assertTrue(
        lightFlick.totalRotationDeg() + 20.0 < mediumFlick.totalRotationDeg(),
        "Light=" + lightFlick.totalRotationDeg() + " vs Medium=" + mediumFlick.totalRotationDeg());
    assertTrue(
        mediumFlick.totalRotationDeg() + 20.0 < fullFlick.totalRotationDeg(),
        "Medium=" + mediumFlick.totalRotationDeg() + " vs Full=" + fullFlick.totalRotationDeg());
    assertTrue(lightFlick.stepsToFinish() < mediumFlick.stepsToFinish());
    assertTrue(mediumFlick.stepsToFinish() < fullFlick.stepsToFinish());
  }

  @Test
  void releasingRbMidArcEndsDodgeImmediately() {
    SimResult releasedEarly = simulateZeroToFlick(Rotation2d.kZero, 90.0, 1.0, 10, 3.6, 4.035);
    SimResult heldFull = simulateZeroToFlick(Rotation2d.kZero, 90.0, 1.0, 65, 3.6, 4.035);

    assertEquals(10, releasedEarly.stepsToFinish());
    assertTrue(
        releasedEarly.totalRotationDeg() < heldFull.totalRotationDeg() - 45.0,
        "Early release deg="
            + releasedEarly.totalRotationDeg()
            + " vs full hold deg="
            + heldFull.totalRotationDeg());
  }

  @Test
  void fieldOrientedMatadorCutIsInvariantToInitialRobotHeading() {
    SimResult noseForward = simulateZeroToFlick(Rotation2d.kZero, -90.0, 1.0, 65, 3.6, 4.035);
    SimResult noseLeft =
        simulateZeroToFlick(Rotation2d.fromDegrees(90.0), -90.0, 1.0, 65, 3.6, 4.035);
    SimResult noseBack =
        simulateZeroToFlick(Rotation2d.fromDegrees(180.0), -90.0, 1.0, 65, 3.6, 4.035);

    assertTrue(noseForward.finalPose().getY() < 4.035 - 0.65);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseLeft.maxLateralOffsetMeters(), 0.06);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseBack.maxLateralOffsetMeters(), 0.06);
  }

  @Test
  void standstillZeroToFlickArcsInFlickedDirectionAndRequiresRbRepressAfterCompletion() {
    SimResult leftFromStop = simulateZeroToFlick(Rotation2d.kZero, 90.0, 0.85, 65, 0.0, 4.035);
    SimResult rightFromStop = simulateZeroToFlick(Rotation2d.kZero, -90.0, 0.85, 65, 0.0, 4.035);

    assertTrue(
        leftFromStop.finalPose().getY() > 4.035 + 0.55,
        "Standstill +Y flick must arc left (+Y), got y=" + leftFromStop.finalPose().getY());
    assertTrue(
        rightFromStop.finalPose().getY() < 4.035 - 0.55,
        "Standstill -Y flick must arc right (-Y), got y=" + rightFromStop.finalPose().getY());

    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(),
            profile.maxModuleSpeedMetersPerSec(),
            new SwerveDodge.Config());
    dodge.start(Rotation2d.kZero);
    ChassisState zeroState =
        new ChassisState(Pose2d.kZero, new ChassisSpeeds(), new ChassisAccels(), 0.02, 0.0);
    dodge.step(new ChassisSpeeds(), zeroState, true);
    dodge.step(new ChassisSpeeds(0.0, 2.5, 0.0), zeroState, true);
    assertEquals(SwerveDodge.Archetype.MATADOR_CUT, dodge.getArchetype());

    SwerveDodge.DodgeStep doneStep =
        dodge.step(
            new ChassisSpeeds(),
            new ChassisState(
                new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-140.0)),
                new ChassisSpeeds(),
                new ChassisAccels(),
                0.20,
                0.20),
            true);
    assertTrue(doneStep.finished());

    dodge.step(new ChassisSpeeds(), zeroState, true);
    SwerveDodge.DodgeStep blocked = dodge.step(new ChassisSpeeds(0.0, 3.5, 0.0), zeroState, true);
    assertTrue(blocked.finished());
    assertEquals(SwerveDodge.Archetype.NONE, blocked.archetype());
  }
}
