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
    boolean wasArcing = false;
    int arcEndStep = -1;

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
      if (ds.archetype() == SwerveDodge.Archetype.MATADOR_CUT) {
        wasArcing = true;
      } else if (wasArcing && arcEndStep < 0) {
        arcEndStep = step;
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
        arcEndStep);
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
  void rightStickLeftDodgesLeftAndRightStickRightDodgesRight() {
    // Flick Right Stick Left (+1.0 = +omega) -> dodges LEFT (+Y) around dead-ahead defender;
    // Flick Right Stick Right (-1.0 = -omega) -> dodges RIGHT (-Y) around dead-ahead defender.
    SimResult flickLeftDodgesLeft =
        simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult flickRightDodgesRight =
        simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.0, 2, 65, 3.6, 4.035);

    assertTrue(
        flickLeftDodgesLeft.finalPose().getY() > 4.035 + 0.65,
        "Flick Left (+omega) must dodge Left (+Y), got y="
            + flickLeftDodgesLeft.finalPose().getY());
    assertTrue(
        flickRightDodgesRight.finalPose().getY() < 4.035 - 0.65,
        "Flick Right (-omega) must dodge Right (-Y), got y="
            + flickRightDodgesRight.finalPose().getY());
    assertTrue(flickLeftDodgesLeft.maxLateralOffsetMeters() > 0.85);
    assertTrue(flickLeftDodgesLeft.minObstacleDistMeters() > 0.75);
    assertTrue(
        flickLeftDodgesLeft.totalRotationDeg() > 125.0
            && flickLeftDodgesLeft.totalRotationDeg() < 175.0);
    assertEquals(0.85, flickLeftDodgesLeft.peakRumble(), 1e-6);
  }

  @Test
  void rightStickDeflectionScalesArcSweepSmoothlyFromShortCutToFullWrap() {
    SimResult lightTurn = simulateRightStickDodge(Rotation2d.kZero, 1.0, 0.16, 1, 65, 3.6, 4.035);
    SimResult mediumTurn = simulateRightStickDodge(Rotation2d.kZero, 1.0, 0.50, 1, 65, 3.6, 4.035);
    SimResult fullTurn = simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.00, 1, 65, 3.6, 4.035);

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
    SimResult releasedEarly = simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.0, 0, 9, 3.6, 4.035);
    SimResult heldFull = simulateRightStickDodge(Rotation2d.kZero, 1.0, 1.0, 0, 65, 3.6, 4.035);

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
    // Flick Right (-1.0) dodges Right (-Y) identically at ANY continuous heading (including 45 deg
    // and -115 deg, not just multiples of 90 deg!).
    SimResult noseForward = simulateRightStickDodge(Rotation2d.kZero, -1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult nose45 =
        simulateRightStickDodge(Rotation2d.fromDegrees(45.0), -1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult nosePostDodge =
        simulateRightStickDodge(Rotation2d.fromDegrees(-115.0), -1.0, 1.0, 0, 65, 3.6, 4.035);
    SimResult noseBack =
        simulateRightStickDodge(Rotation2d.fromDegrees(180.0), -1.0, 1.0, 0, 65, 3.6, 4.035);

    assertTrue(noseForward.finalPose().getY() < 4.035 - 0.65);
    assertEquals(noseForward.maxLateralOffsetMeters(), nose45.maxLateralOffsetMeters(), 0.06);
    assertEquals(
        noseForward.maxLateralOffsetMeters(), nosePostDodge.maxLateralOffsetMeters(), 0.06);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseBack.maxLateralOffsetMeters(), 0.06);
  }

  @Test
  void holdingRbContinuouslyAllowsRepeatedChainedDodgesWithoutReleasingRb() {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);

    double dt = 0.02;
    Pose2d pose = new Pose2d(1.5, 4.0, Rotation2d.kZero);
    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    ChassisSpeeds initVel = new ChassisSpeeds(3.6, 0.0, 0.0);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleStates(initVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    dodge.start(pose.getRotation());
    int distinctDodgeStarts = 0;
    boolean prevArcing = false;
    double yAfterFirst = Double.NaN;
    double yAfterSecond = Double.NaN;

    // RB stays held continuously for all 148 steps (~3.0 s)!
    // Flick #1 Left (+omega) at steps [2..5], Flick #2 Right (-omega) at steps [48..51],
    // Flick #3 Left (+omega) at steps [94..97].
    for (int step = 0; step < 148; step++) {
      double omega = 0.0;
      if (step >= 2 && step <= 5) {
        omega = +0.75 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 48 && step <= 51) {
        omega = -0.75 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 94 && step <= 97) {
        omega = +0.75 * cfg.maxDriverOmegaRadPerSec;
      }

      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(
              new ChassisSpeeds(maxSpd, 0.0, omega), pose.getRotation());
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

      if (step == 44) yAfterFirst = pose.getY();
      if (step == 90) yAfterSecond = pose.getY();
    }

    assertEquals(3, distinctDodgeStarts, "Expected 3 chained dodges on one continuous RB hold");
    assertTrue(yAfterFirst > 4.0 + 0.55, "First Left flick must shift +Y, got " + yAfterFirst);
    assertTrue(
        yAfterSecond < yAfterFirst - 0.55,
        "Second Right flick must cut back -Y, got " + yAfterSecond + " vs " + yAfterFirst);
    assertTrue(
        pose.getY() > yAfterSecond + 0.55,
        "Third Left flick must cut +Y again, got " + pose.getY() + " vs " + yAfterSecond);

    // Verify mid-dodge subsequent flicks cancel the active dodge and immediately start a new one!
    Pose2d midCancelPose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
    SwerveSetpoint midSp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleStates(initVel),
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
      // Flick Left (+omega) at steps [1..3], then MID-DODGE at step 9 snap Right (-omega) [9..12]!
      double omega = 0.0;
      if (step >= 1 && step <= 3) {
        omega = +1.0 * cfg.maxDriverOmegaRadPerSec;
      } else if (step >= 9 && step <= 12) {
        omega = -1.0 * cfg.maxDriverOmegaRadPerSec;
      }
      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(
              new ChassisSpeeds(maxSpd, 0.0, omega), midCancelPose.getRotation());
      ChassisState st =
          new ChassisState(midCancelPose, midSp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      SwerveDodge.DodgeStep ds = cancelTest.step(driverRobot, st, true);
      if (step == 9) {
        // Fresh rumble pulse proves the previous dodge was canceled and a new one started!
        rumbleOnCancelFrame = ds.rumbleIntensity();
        yPeakLeftBeforeCancel = midCancelPose.getY();
      }

      Translation2d cor = ds.centerOfRotationRobot();
      ChassisSpeeds desiredCenter =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();
      midSp = gen.generate(midSp, desiredCenter, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisSpeeds body = kin.toChassisSpeeds(midSp.moduleStates);
      midCancelPose =
          integrateTwist(
              midCancelPose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);
    }

    assertEquals(0.85, rumbleOnCancelFrame, 1e-6, "Mid-dodge flick must restart rumble pulse");
    assertTrue(
        yPeakLeftBeforeCancel > 4.0 + 0.03,
        "Initial Left dodge should start moving +Y before cancel, got " + yPeakLeftBeforeCancel);
    assertTrue(
        midCancelPose.getY() < yPeakLeftBeforeCancel - 0.55,
        "Mid-dodge Right flick must cancel Left dodge and cut hard -Y, got finalY="
            + midCancelPose.getY()
            + " vs cancelY="
            + yPeakLeftBeforeCancel);

    // Also verify same-direction mid-dodge re-flick (flick Left -> 0 -> flick Left mid-arc)
    // resets elapsed timer & triggers a fresh dodge!
    SwerveDodge.Engine sameDirCancel =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg);
    sameDirCancel.start(Rotation2d.kZero);
    ChassisState s0 =
        new ChassisState(
            Pose2d.kZero, new ChassisSpeeds(3.0, 0.0, 0.0), new ChassisAccels(), 0.02, 0.0);
    sameDirCancel.step(new ChassisSpeeds(3.0, 0.0, 7.0), s0, true);
    // Advance past the 90 ms high-rumble window while releasing Right Stick to 0:
    for (int i = 0; i < 6; i++) {
      SwerveDodge.DodgeStep mid = sameDirCancel.step(new ChassisSpeeds(3.0, 0.0, 0.0), s0, true);
      if (i == 5) assertEquals(0.35, mid.rumbleIntensity(), 1e-6);
    }
    // Re-flick in the SAME direction (+7.0) mid-arc -> cancels & restarts (fresh 0.85 rumble)!
    SwerveDodge.DodgeStep restarted =
        sameDirCancel.step(new ChassisSpeeds(3.0, 0.0, 7.0), s0, true);
    assertEquals(SwerveDodge.Archetype.MATADOR_CUT, restarted.archetype());
    assertEquals(0.85, restarted.rumbleIntensity(), 1e-6);
  }
}
