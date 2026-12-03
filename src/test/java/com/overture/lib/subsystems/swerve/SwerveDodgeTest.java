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
   * Simulates: driving continuously along +X on Left Stick (NEVER letting go of Left Stick!),
   * pressing RB at step 0, and pushing/flicking Right Stick ({@code turnSign * turnFraction}) at
   * {@code turnStartStep} while holding RB for {@code rbHoldSteps}.
   */
  private static SimResult simulateRightStickDodge(
      Rotation2d startHeading,
      double turnSign,
      double turnFraction,
      int turnStartStep,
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

    double maxSpd = profile.maxModuleSpeedMetersPerSec();

    for (int step = 0; step < 65; step++) {
      boolean rbHeld = step < rbHoldSteps;
      // Left Stick stays pinned forward (+X) the entire time without ever letting go!
      double driverOmega =
          (step >= turnStartStep && step < turnStartStep + 4)
              ? turnSign * turnFraction * cfg.maxDriverOmegaRadPerSec
              : 0.0;
      ChassisSpeeds driverField = new ChassisSpeeds(maxSpd, 0.0, driverOmega);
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
  void holdingRbWithCenteredRightStickPassesLeftStickDrivingThroughUntouched() {
    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    Pose2d pose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
    ChassisSpeeds driving = new ChassisSpeeds(3.8, 1.4, 0.0);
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
      assertEquals(0.0, ds.fulcrumSpeedsRobot().omegaRadiansPerSecond, 1e-9);
    }
  }

  @Test
  void rightStickFlickWhileDrivingTriggersMatadorCutAndClearsDeadAheadDefender() {
    // CW spin (-1.0 = Right Stick Right) plants front-left corner and vaults +Y around defender;
    // CCW spin (+1.0 = Right Stick Left) plants front-right corner and vaults -Y around defender.
    SimResult cwVaultLeft = simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult ccwVaultRight =
        simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.0, 2, 65, 3.6, 4.035);

    assertTrue(cwVaultLeft.finalPose().getY() > 4.035 + 0.65);
    assertTrue(ccwVaultRight.finalPose().getY() < 4.035 - 0.65);
    assertTrue(cwVaultLeft.maxLateralOffsetMeters() > 0.85);
    assertTrue(cwVaultLeft.minObstacleDistMeters() > 0.75);
    assertTrue(cwVaultLeft.totalRotationDeg() > 125.0 && cwVaultLeft.totalRotationDeg() < 175.0);
    assertEquals(0.85, cwVaultLeft.peakRumble(), 1e-6);
  }

  @Test
  void rightStickDeflectionScalesArcSweepSmoothlyFromShortCutToFullWrap() {
    SimResult lightTurn = simulateRightStickDodge(Rotation2d.kZero, -1.0, 0.16, 1, 65, 3.6, 4.035);
    SimResult mediumTurn = simulateRightStickDodge(Rotation2d.kZero, -1.0, 0.50, 1, 65, 3.6, 4.035);
    SimResult fullTurn = simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.00, 1, 65, 3.6, 4.035);

    assertTrue(
        lightTurn.totalRotationDeg() + 20.0 < mediumTurn.totalRotationDeg(),
        "Light=" + lightTurn.totalRotationDeg() + " vs Medium=" + mediumTurn.totalRotationDeg());
    assertTrue(
        mediumTurn.totalRotationDeg() + 20.0 < fullTurn.totalRotationDeg(),
        "Medium=" + mediumTurn.totalRotationDeg() + " vs Full=" + fullTurn.totalRotationDeg());
    assertTrue(lightTurn.stepsToFinish() < mediumTurn.stepsToFinish());
    assertTrue(mediumTurn.stepsToFinish() < fullTurn.stepsToFinish());
  }

  @Test
  void releasingRbMidArcEndsDodgeImmediately() {
    SimResult releasedEarly =
        simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.0, 0, 9, 3.6, 4.035);
    SimResult heldFull = simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.0, 0, 65, 3.6, 4.035);

    assertEquals(9, releasedEarly.stepsToFinish());
    assertTrue(
        releasedEarly.totalRotationDeg() < heldFull.totalRotationDeg() - 45.0,
        "Early release deg="
            + releasedEarly.totalRotationDeg()
            + " vs full hold deg="
            + heldFull.totalRotationDeg());
  }

  @Test
  void fieldOrientedMatadorCutIsInvariantToInitialRobotHeading() {
    SimResult noseForward = simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult noseLeft =
        simulateRightStickDodge(Rotation2d.fromDegrees(90.0), 1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult noseBack =
        simulateRightStickDodge(Rotation2d.fromDegrees(180.0), 1.0, 1.0, 0, 65, 3.6, 4.035);

    assertTrue(noseForward.finalPose().getY() < 4.035 - 0.65);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseLeft.maxLateralOffsetMeters(), 0.06);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseBack.maxLateralOffsetMeters(), 0.06);
  }

  @Test
  void standstillRightStickTriggersArcAndRequiresRbRepressAfterCompletion() {
    SimResult fromStopCw = simulateRightStickDodge(Rotation2d.kZero, -1.0, 0.85, 0, 65, 0.0, 4.035);
    SimResult fromStopCcw = simulateRightStickDodge(Rotation2d.kZero, 1.0, 0.85, 0, 65, 0.0, 4.035);

    assertTrue(fromStopCw.finalPose().getY() > 4.035 + 0.50);
    assertTrue(fromStopCcw.finalPose().getY() < 4.035 - 0.50);

    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(),
            profile.maxModuleSpeedMetersPerSec(),
            new SwerveDodge.Config());
    dodge.start(Rotation2d.kZero);
    ChassisState zeroState =
        new ChassisState(Pose2d.kZero, new ChassisSpeeds(), new ChassisAccels(), 0.02, 0.0);
    dodge.step(new ChassisSpeeds(3.0, 0.0, -6.0), zeroState, true);
    assertEquals(SwerveDodge.Archetype.MATADOR_CUT, dodge.getArchetype());

    SwerveDodge.DodgeStep doneStep =
        dodge.step(
            new ChassisSpeeds(3.0, 0.0, 0.0),
            new ChassisState(
                new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-140.0)),
                new ChassisSpeeds(),
                new ChassisAccels(),
                0.20,
                0.20),
            true);
    assertTrue(doneStep.finished());

    SwerveDodge.DodgeStep blocked = dodge.step(new ChassisSpeeds(3.0, 0.0, -8.0), zeroState, true);
    assertTrue(blocked.finished());
    assertEquals(SwerveDodge.Archetype.NONE, blocked.archetype());
  }
}
