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
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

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

  private static SimResult simulateRightStickDodge(
      Rotation2d startHeading,
      double signedTurnFraction,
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
    ChassisVelocities initRobotVel =
        new ChassisVelocities(initialSpeedMps, 0.0, 0.0).toRobotRelative(startHeading);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initRobotVel,
            kin.toSwerveModuleVelocities(initRobotVel),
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
    boolean wasArcing = false;
    int arcEndStep = -1;

    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    double driveVx = initialSpeedMps > 0.1 ? maxSpd : 0.0;

    for (int step = 0; step < 65; step++) {
      boolean rbHeld = step < rbHoldSteps;
      // Left Stick never lets go; Right Stick flicks for steps [1..4].
      double omegaCmd =
          (step >= 1 && step <= 4) ? signedTurnFraction * cfg.maxDriverOmegaRadPerSec : 0.0;
      ChassisVelocities driverField = new ChassisVelocities(driveVx, 0.0, omegaCmd);
      ChassisVelocities driverRobot = driverField.toRobotRelative(pose.getRotation());
      ChassisState state =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);

      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, state, rbHeld);
      peakRumble = Math.max(peakRumble, ds.rumbleIntensity());
      if (ds.archetype() == SwerveDodge.Archetype.MATADOR_CUT) {
        wasArcing = true;
      } else if (wasArcing && arcEndStep < 0) {
        arcEndStep = step;
      }

      Translation2d cor = ds.centerOfRotationRobot();
      ChassisVelocities desiredCenter =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();

      sp = gen.generate(sp, desiredCenter, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisVelocities body = kin.toChassisVelocities(sp.moduleStates);
      pose = integrateTwist(pose, body.vx * dt, body.vy * dt, body.omega * dt);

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
        arcEndStep);
  }

  @Test
  void holdingRbWithCenteredRightStickPassesLeftStickDrivingThroughUntouched() {
    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    Pose2d pose = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
    ChassisVelocities driving = new ChassisVelocities(3.5, 1.2, 0.0);
    dodge.start(pose.getRotation());

    for (int step = 0; step < 25; step++) {
      ChassisState st = new ChassisState(pose, driving, new ChassisAccels(), 0.02, step * 0.02);
      SwerveDodge.DodgeStep ds = dodge.step(driving, st, true);
      assertEquals(SwerveDodge.Archetype.NONE, ds.archetype());
      assertFalse(ds.finished());
      assertEquals(0.0, ds.centerOfRotationRobot().getNorm(), 1e-9);
      assertEquals(0.0, ds.rumbleIntensity(), 1e-9);
      assertEquals(driving.vx, ds.fulcrumSpeedsRobot().vx, 1e-9);
      assertEquals(driving.vy, ds.fulcrumSpeedsRobot().vy, 1e-9);
      assertEquals(0.0, ds.fulcrumSpeedsRobot().omega, 1e-9);
    }
  }

  @Test
  void rightStickLeftDodgesLeftAndRightStickRightDodgesRight() {
    // Flick Right Stick Left (+1.0 = +omega) -> dodges LEFT (+Y) around dead-ahead defender;
    // Flick Right Stick Right (-1.0 = -omega) -> dodges RIGHT (-Y) around dead-ahead defender.
    SimResult flickLeft = simulateRightStickDodge(Rotation2d.ZERO, 1.0, 65, 3.6, 4.035);
    SimResult flickRight = simulateRightStickDodge(Rotation2d.ZERO, -1.0, 65, 3.6, 4.035);

    assertTrue(flickLeft.finalPose().getY() > 4.035 + 0.65);
    assertTrue(flickRight.finalPose().getY() < 4.035 - 0.65);
    assertTrue(flickLeft.maxLateralOffsetMeters() > 0.80);
    assertTrue(flickLeft.minObstacleDistMeters() > 0.72);
    assertTrue(flickLeft.totalRotationDeg() > 125.0 && flickLeft.totalRotationDeg() < 175.0);
    assertEquals(0.85, flickLeft.peakRumble(), 1e-6);
  }

  @Test
  void rightStickDeflectionScalesArcSweepSmoothlyFromShortCutToFullWrap() {
    SimResult lightFlick = simulateRightStickDodge(Rotation2d.ZERO, 0.20, 65, 3.6, 4.035);
    SimResult mediumFlick = simulateRightStickDodge(Rotation2d.ZERO, 0.55, 65, 3.6, 4.035);
    SimResult fullFlick = simulateRightStickDodge(Rotation2d.ZERO, 1.00, 65, 3.6, 4.035);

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
    SimResult releasedEarly = simulateRightStickDodge(Rotation2d.ZERO, 1.0, 10, 3.6, 4.035);
    SimResult heldFull = simulateRightStickDodge(Rotation2d.ZERO, 1.0, 65, 3.6, 4.035);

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
    SimResult noseForward = simulateRightStickDodge(Rotation2d.ZERO, -1.0, 65, 3.6, 4.035);
    SimResult nose45 = simulateRightStickDodge(Rotation2d.fromDegrees(45.0), -1.0, 65, 3.6, 4.035);
    SimResult nosePostDodge =
        simulateRightStickDodge(Rotation2d.fromDegrees(-115.0), -1.0, 65, 3.6, 4.035);
    SimResult noseBack =
        simulateRightStickDodge(Rotation2d.fromDegrees(180.0), -1.0, 65, 3.6, 4.035);

    assertTrue(noseForward.finalPose().getY() < 4.035 - 0.65);
    assertEquals(noseForward.maxLateralOffsetMeters(), nose45.maxLateralOffsetMeters(), 0.06);
    assertEquals(
        noseForward.maxLateralOffsetMeters(), nosePostDodge.maxLateralOffsetMeters(), 0.06);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseBack.maxLateralOffsetMeters(), 0.06);
  }

  @Test
  void holdingRbContinuouslyAllowsRepeatedChainedAndMidDodgeCanceledDodges() {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    double dt = 0.02;
    Pose2d pose = new Pose2d(1.5, 4.0, Rotation2d.ZERO);
    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    ChassisVelocities initVel = new ChassisVelocities(3.6, 0.0, 0.0);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleVelocities(initVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    dodge.start(pose.getRotation());
    int distinctDodgeStarts = 0;
    boolean prevArcing = false;
    double yAfterFirst = Double.NaN;
    double yAfterSecond = Double.NaN;

    for (int step = 0; step < 148; step++) {
      double omega = 0.0;
      if (step >= 2 && step <= 5) {
        omega = +0.75 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 48 && step <= 51) {
        omega = -0.75 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 94 && step <= 97) {
        omega = +0.75 * cfg.maxDriverOmegaRadPerSec;
      }

      ChassisVelocities driverRobot =
          new ChassisVelocities(maxSpd, 0.0, omega).toRobotRelative(pose.getRotation());
      ChassisState st =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, st, true);
      assertFalse(ds.finished(), "Dodge session must stay alive while RB remains held");

      boolean arcing = ds.archetype() == SwerveDodge.Archetype.MATADOR_CUT;
      if (arcing && !prevArcing) {
        distinctDodgeStarts++;
      }
      prevArcing = arcing;

      Translation2d cor = ds.centerOfRotationRobot();
      ChassisVelocities desiredCenter =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();
      sp = gen.generate(sp, desiredCenter, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisVelocities body = kin.toChassisVelocities(sp.moduleStates);
      pose = integrateTwist(pose, body.vx * dt, body.vy * dt, body.omega * dt);

      if (step == 44) yAfterFirst = pose.getY();
      if (step == 90) yAfterSecond = pose.getY();
    }

    assertEquals(3, distinctDodgeStarts, "Expected 3 chained dodges on one continuous RB hold");
    assertTrue(yAfterFirst > 4.0 + 0.55);
    assertTrue(yAfterSecond < yAfterFirst - 0.55);
    assertTrue(pose.getY() > yAfterSecond + 0.55);

    // Mid-dodge subsequent flick cancels the active dodge and starts a new one immediately:
    Pose2d midCancelPose = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
    SwerveSetpoint midSp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleVelocities(initVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);
    SwerveDodge.Engine cancelTest =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);
    cancelTest.start(midCancelPose.getRotation());

    double yPeakLeftBeforeCancel = 4.0;
    double rumbleOnCancelFrame = 0.0;
    for (int step = 0; step < 48; step++) {
      double omega = 0.0;
      if (step >= 1 && step <= 3) {
        omega = +1.0 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 9 && step <= 12) {
        omega = -1.0 * cfg.maxDriverOmegaRadPerSec;
      }
      ChassisVelocities driverRobot =
          new ChassisVelocities(maxSpd, 0.0, omega).toRobotRelative(midCancelPose.getRotation());
      ChassisState st =
          new ChassisState(midCancelPose, midSp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      SwerveDodge.DodgeStep ds = cancelTest.step(driverRobot, st, true);
      if (step == 9) {
        rumbleOnCancelFrame = ds.rumbleIntensity();
        yPeakLeftBeforeCancel = midCancelPose.getY();
      }

      Translation2d cor = ds.centerOfRotationRobot();
      ChassisVelocities desiredCenter =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();
      midSp = gen.generate(midSp, desiredCenter, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisVelocities body = kin.toChassisVelocities(midSp.moduleStates);
      midCancelPose = integrateTwist(midCancelPose, body.vx * dt, body.vy * dt, body.omega * dt);
    }

    assertEquals(0.85, rumbleOnCancelFrame, 1e-6, "Mid-dodge flick must restart rumble pulse");
    assertTrue(yPeakLeftBeforeCancel > 4.0 + 0.03);
    assertTrue(midCancelPose.getY() < yPeakLeftBeforeCancel - 0.55);

    // Same-direction mid-dodge re-flick (flick -> 0 -> flick mid-arc) cancels & restarts too:
    SwerveDodge.Engine sameDirCancel =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);
    sameDirCancel.start(Rotation2d.ZERO);
    ChassisState s0 =
        new ChassisState(
            Pose2d.ZERO, new ChassisVelocities(3.0, 0.0, 0.0), new ChassisAccels(), 0.02, 0.0);
    sameDirCancel.step(new ChassisVelocities(3.0, 0.0, 7.0), s0, true);
    for (int i = 0; i < 6; i++) {
      SwerveDodge.DodgeStep mid =
          sameDirCancel.step(new ChassisVelocities(3.0, 0.0, 0.0), s0, true);
      if (i == 5) assertEquals(0.35, mid.rumbleIntensity(), 1e-6);
    }
    SwerveDodge.DodgeStep restarted =
        sameDirCancel.step(new ChassisVelocities(3.0, 0.0, 7.0), s0, true);
    assertEquals(SwerveDodge.Archetype.MATADOR_CUT, restarted.archetype());
    assertEquals(0.85, restarted.rumbleIntensity(), 1e-6);
  }
}
