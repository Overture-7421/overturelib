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
      ChassisSpeeds finalFieldVel,
      double maxLateralOffsetMeters,
      double minObstacleDistMeters,
      double totalRotationDeg,
      double peakRumble,
      boolean wasParry,
      int stepsToFinish) {}

  private static SimResult simulateVaultApproach(
      Rotation2d startHeading,
      double stickAngleDeg,
      int holdSteps,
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

    // Defender sits dead-ahead 1.60 m downfield (~0.44 s reaction window at 3.6 m/s).
    Translation2d defenderCenter = new Translation2d(3.60, startY);
    dodge.start(pose.getRotation());

    double maxLat = 0.0;
    double minObsDist = Double.POSITIVE_INFINITY;
    double unwrappedYaw = 0.0;
    Rotation2d prevRot = pose.getRotation();
    double peakRumble = 0.0;
    int finishedStep = -1;
    boolean wasParry = false;

    double stickRad = Units.degreesToRadians(stickAngleDeg);
    double maxSpd = profile.maxModuleSpeedMetersPerSec();

    for (int step = 0; step < 65; step++) {
      // Driver holds stick slightly angled into the open lane during juke, then straight +X after.
      double curStickAngle = dodge.isFinished() ? 0.0 : stickRad;
      ChassisSpeeds driverField =
          new ChassisSpeeds(
              maxSpd * Math.cos(curStickAngle), maxSpd * Math.sin(curStickAngle), 0.0);
      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(driverField, pose.getRotation());

      ChassisState state =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      boolean held = step < holdSteps;
      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, state, false, held);
      if (step == 0) {
        wasParry = dodge.isContactParry();
      }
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

    ChassisSpeeds finalField =
        ChassisSpeeds.fromRobotRelativeSpeeds(sp.chassisSpeeds, pose.getRotation());
    return new SimResult(
        pose,
        finalField,
        maxLat,
        minObsDist,
        Math.abs(Units.radiansToDegrees(unwrappedYaw)),
        peakRumble,
        wasParry,
        finishedStep);
  }

  @Test
  void vaultJukeClearsDeadAheadDefenderAndAutoReleasesWithoutOverspin() {
    // Sideways 85-deg Matador Cut while holding RB: must vault > 0.85 m left around the dead-ahead
    // defender, auto-complete near ~125-160 deg (never spinning 360 deg!), and exit fast downfield.
    SimResult res = simulateVaultApproach(Rotation2d.kZero, 85.0, 65, 3.6, 4.035);

    assertFalse(res.wasParry());
    assertTrue(
        res.maxLateralOffsetMeters() > 0.85,
        "Expected >0.85m lateral vault to clear defender, got " + res.maxLateralOffsetMeters());
    assertTrue(
        res.minObstacleDistMeters() > 0.75,
        "Expected >0.75m center-to-center clearance past dead-ahead defender, got "
            + res.minObstacleDistMeters());
    assertTrue(
        res.totalRotationDeg() > 115.0 && res.totalRotationDeg() < 175.0,
        "Expected bounded ~125-160 deg whip without overspin, got " + res.totalRotationDeg());
    assertTrue(
        res.stepsToFinish() > 8 && res.stepsToFinish() < 48,
        "Expected crisp completion, got steps=" + res.stepsToFinish());
    assertTrue(
        res.finalFieldVel().vxMetersPerSecond > 3.4,
        "Expected full downfield exit sprint, got vx=" + res.finalFieldVel().vxMetersPerSecond);
    assertTrue(
        Math.abs(res.finalFieldVel().omegaRadiansPerSecond) < 0.25,
        "Expected crisp spin stop after exit, got omega="
            + res.finalFieldVel().omegaRadiansPerSecond);
    assertEquals(0.80, res.peakRumble(), 1e-6);
  }

  @Test
  void tapQuickCutCommitsToShorterArcThanFullHold() {
    // 2-step (40 ms) button tap vs sustained hold on Matador Cut: tap must complete the minimum
    // quick-cut (~68-95 deg) and finish sooner than a full hold (~132-155 deg).
    SimResult tap = simulateVaultApproach(Rotation2d.kZero, 85.0, 2, 3.6, 4.035);
    SimResult hold = simulateVaultApproach(Rotation2d.kZero, 85.0, 65, 3.6, 4.035);

    assertTrue(
        tap.totalRotationDeg() > 55.0 && tap.totalRotationDeg() < hold.totalRotationDeg() - 30.0,
        "Tap deg=" + tap.totalRotationDeg() + " vs hold deg=" + hold.totalRotationDeg());
    assertTrue(tap.stepsToFinish() < hold.stepsToFinish());
    assertTrue(tap.maxLateralOffsetMeters() > 0.50);
  }

  @Test
  void fieldOrientedDodgeIsInvariantToInitialRobotHeading() {
    SimResult noseForward = simulateVaultApproach(Rotation2d.kZero, -85.0, 65, 3.6, 4.035);
    SimResult noseLeft = simulateVaultApproach(Rotation2d.fromDegrees(90.0), -85.0, 65, 3.6, 4.035);
    SimResult shooterForward =
        simulateVaultApproach(Rotation2d.fromDegrees(180.0), -85.0, 65, 3.6, 4.035);

    // All three starting headings must juke RIGHT (-Y) by the same lateral distance (~within 6 cm).
    assertTrue(noseForward.finalPose().getY() < 4.035 - 0.65);
    assertEquals(noseForward.maxLateralOffsetMeters(), noseLeft.maxLateralOffsetMeters(), 0.06);
    assertEquals(
        noseForward.maxLateralOffsetMeters(), shooterForward.maxLateralOffsetMeters(), 0.06);
    assertEquals(noseForward.totalRotationDeg(), shooterForward.totalRotationDeg(), 8.0);
  }

  @Test
  void sidelineAssistAndContactParryTriggerAutomatically() {
    // Straight-ahead stick (0 deg) near bottom wall (y = 0.8 m) must juke +Y toward center field;
    // near top wall (y = 7.3 m) must juke -Y toward center field.
    SimResult nearBottomWall = simulateVaultApproach(Rotation2d.kZero, 0.0, 65, 3.6, 0.80);
    SimResult nearTopWall = simulateVaultApproach(Rotation2d.kZero, 0.0, 65, 3.6, 7.30);
    assertTrue(
        nearBottomWall.finalPose().getY() > 0.80 + 0.65,
        "Near bottom wall should juke +Y toward center, got y="
            + nearBottomWall.finalPose().getY());
    assertTrue(
        nearTopWall.finalPose().getY() < 7.30 - 0.65,
        "Near top wall should juke -Y toward center, got y=" + nearTopWall.finalPose().getY());

    // Pinned against defender (driver asks 4.39 m/s, measured = 0.15 m/s) triggers Contact Parry
    // with 1.0 rumble and extended bumper-corner fulcrum.
    SimResult parry = simulateVaultApproach(Rotation2d.kZero, 20.0, 65, 0.15, 4.035);
    assertTrue(parry.wasParry(), "Pinned speed deficit should trigger Contact Parry roll-off");
    assertEquals(1.0, parry.peakRumble(), 1e-6);
    assertTrue(parry.totalRotationDeg() > 140.0);
  }

  @Test
  void analogStickAngleSeparatesWaveDashFromMatadorCut() {
    SimResult waveDash = simulateVaultApproach(Rotation2d.kZero, 25.0, 65, 3.6, 4.035);
    SimResult matadorSideways = simulateVaultApproach(Rotation2d.kZero, 85.0, 65, 3.6, 4.035);
    SimResult matadorWide = simulateVaultApproach(Rotation2d.kZero, 135.0, 65, 3.6, 4.035);

    // Wave-Dash slashes far downfield at speed, while Sideways/Wide flicks both execute Matador Cut
    // (never throwing the robot backward if the thumb overshoots 90 deg).
    assertTrue(
        waveDash.finalPose().getX() > matadorSideways.finalPose().getX() + 0.80,
        "Wave-Dash X="
            + waveDash.finalPose().getX()
            + " vs Matador X="
            + matadorSideways.finalPose().getX());
    assertEquals(matadorSideways.finalPose().getX(), matadorWide.finalPose().getX(), 0.15);
    assertTrue(matadorSideways.minObstacleDistMeters() > waveDash.minObstacleDistMeters());
  }

  @Test
  void realisticBriefStickFlickBeforeOrAfterRbTapTriggersDistinctArchetypes() {
    // Simulate a brief 80 ms thumb flick + 40 ms RB tap (both when flicking 60 ms BEFORE RB and
    // when flicking 40 ms AFTER RB), after which the thumb lets go to (0, 0).
    Pose2d waveBefore = simulateFlickAndTap(30.0, -3);
    Pose2d matadorBefore = simulateFlickAndTap(90.0, -3);
    Pose2d overFlickBefore = simulateFlickAndTap(140.0, -3);

    Pose2d waveAfter = simulateFlickAndTap(30.0, 2);
    Pose2d matadorAfter = simulateFlickAndTap(90.0, 2);

    assertTrue(
        waveBefore.getX() > matadorBefore.getX() + 0.55,
        "Flick-before Wave X=" + waveBefore.getX() + " vs Matador X=" + matadorBefore.getX());
    // Over-flicking past 90 deg to 140 deg cleanly stays Matador Cut instead of retreating!
    assertEquals(matadorBefore.getX(), overFlickBefore.getX(), 0.10);

    assertTrue(
        waveAfter.getX() > matadorAfter.getX() + 0.55,
        "Flick-after Wave X=" + waveAfter.getX() + " vs Matador X=" + matadorAfter.getX());
  }

  @Test
  void wideHumanSweepBeforeAndAfterRbTriggersReliably() {
    // Reproduces real human thumb timing: 220 ms (-11 ticks) pre-RB sweep and +120 ms (+6 ticks)
    // post-RB sweep both reliably trigger distinct Wave-Dash vs Matador trajectories.
    Pose2d waveEarly = simulateFlickAndTap(30.0, -11);
    Pose2d matadorEarly = simulateFlickAndTap(90.0, -11);
    Pose2d waveLate = simulateFlickAndTap(30.0, 6);
    Pose2d matadorLate = simulateFlickAndTap(90.0, 6);

    assertTrue(
        waveEarly.getX() > matadorEarly.getX() + 0.45,
        "220ms-early Wave X=" + waveEarly.getX() + " vs Matador X=" + matadorEarly.getX());
    assertTrue(
        waveLate.getX() > matadorLate.getX() + 0.40,
        "120ms-late Wave X=" + waveLate.getX() + " vs Matador X=" + matadorLate.getX());
  }

  @Test
  void standstillAndSlowRollBurstDirectlyTowardLeftStickInsteadOfPerpendicular() {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.InputHistory hist = new SwerveDodge.InputHistory();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg, hist);

    // Standstill at center field facing +X; driver pushes Left Stick LEFT (+Y) 60 ms AFTER tapping
    // RB -> robot must burst strongly +Y (NOT perpendicular +X!).
    Pose2d pose = new Pose2d(4.0, 4.035, Rotation2d.kZero);
    SwerveSetpoint sp =
        SwerveSetpoint.stationary(
            new Rotation2d[] {
              Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero
            },
            profile.massKg());
    double dt = 0.02;

    dodge.start(pose.getRotation());
    for (int step = 0; step < 25; step++) {
      // Stick is (0, 0) for first 3 ticks (60 ms), then pushed pure +Y (left)!
      ChassisSpeeds stickField = step < 3 ? new ChassisSpeeds() : new ChassisSpeeds(0.0, 3.0, 0.0);
      ChassisSpeeds measField =
          ChassisSpeeds.fromRobotRelativeSpeeds(sp.chassisSpeeds, pose.getRotation());
      hist.record(
          stickField.vxMetersPerSecond,
          stickField.vyMetersPerSecond,
          measField.vxMetersPerSecond,
          measField.vyMetersPerSecond);

      ChassisSpeeds cmdRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(stickField, pose.getRotation());
      ChassisState st =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      SwerveDodge.DodgeStep ds = dodge.step(cmdRobot, st, false, step < 2);
      assertFalse(dodge.isContactParry(), "Standstill launch must NOT false-trigger Contact Parry");
      Translation2d cor = ds.centerOfRotationRobot();
      ChassisSpeeds centerCmd =
          cor.getNorm() > 1e-6
              ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
              : ds.fulcrumSpeedsRobot();
      sp = gen.generate(sp, centerCmd, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      pose =
          integrateTwist(
              pose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);
    }

    assertTrue(
        pose.getY() - 4.035 > 0.70,
        "Expected crisp +Y burst toward Left Stick, got dY=" + (pose.getY() - 4.035));
    assertEquals(4.0, pose.getX(), 0.15, "Should not drift perpendicular to Left Stick");
  }

  @Test
  void launchInertiaAndReversalsDoNotFalseTriggerContactParryWhileTruePinDoes() {
    SwerveDodge.InputHistory hist = new SwerveDodge.InputHistory();
    // 1. Normal launch from 0 m/s with full +4.39 m/s stick (accelerating at ~7 m/s^2):
    double v = 0.0;
    for (int i = 0; i < 15; i++) {
      v = Math.min(4.39, v + 7.0 * 0.02);
      hist.record(4.39, 0.0, v, 0.0);
      assertFalse(
          hist.isPinned(), "Normal launch inertia must never trigger isPinned at step " + i);
    }

    // 2. Full 180-deg stick reversal (+4.0 -> -4.39 m/s) crossing through 0 m/s:
    for (int i = 0; i < 20; i++) {
      v = Math.max(-4.39, v - 8.5 * 0.02);
      hist.record(-4.39, 0.0, v, 0.0);
      assertFalse(
          hist.isPinned(), "180-deg reversal crossing zero speed must never trigger isPinned");
    }

    // 3. Genuine defender/wall pin (commanding -4.0 m/s while stuck at -0.10 m/s for 220 ms):
    for (int i = 0; i < 11; i++) {
      hist.record(-4.0, 0.0, -0.10, 0.0);
    }
    assertTrue(hist.isPinned(), "Sustained 220 ms defender pin must trigger Contact Parry");
  }

  @Test
  void rePressingRbDuringExitBlendOrLateWhipImmediatelyChainsNewDodge() {
    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.InputHistory hist = new SwerveDodge.InputHistory();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg, hist);

    Rotation2d heading = Rotation2d.kZero;
    Pose2d pose = new Pose2d(4.0, 4.0, heading);
    ChassisSpeeds vel = new ChassisSpeeds(3.2, 0.0, 0.0);
    for (int i = 0; i < 6; i++) {
      hist.record(3.2, 0.0, 3.2, 0.0);
    }

    dodge.start(heading);
    // Run 11 ticks (220 ms) with RB released after tick 1, then press RB again on tick 11 with a
    // rightward (-Y) flick!
    for (int step = 0; step < 11; step++) {
      heading = heading.minus(Rotation2d.fromDegrees(7.0));
      pose = new Pose2d(4.0 + step * 0.05, 4.0, heading);
      ChassisState st = new ChassisState(pose, vel, new ChassisAccels(), 0.02, step * 0.02);
      dodge.step(new ChassisSpeeds(3.2, 0.0, 0.0), st, false, step < 2);
    }

    // Fresh RB press at step 11 with rightward stick flick -> must immediately chain a new dodge!
    ChassisSpeeds rightStickRobot =
        ChassisSpeeds.fromFieldRelativeSpeeds(new ChassisSpeeds(2.0, -3.0, 0.0), heading);
    ChassisState st11 = new ChassisState(pose, vel, new ChassisAccels(), 0.02, 0.22);
    SwerveDodge.DodgeStep chained = dodge.step(rightStickRobot, st11, false, true);
    assertFalse(
        chained.finished(), "Second RB press must chain a new active dodge instead of dropping");
    assertEquals(
        0.80, chained.rumbleIntensity(), 1e-6, "Chained dodge must fire fresh initial rumble");
  }

  private static Pose2d simulateFlickAndTap(double flickAngleDeg, int flickOffsetStepsFromRb) {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.InputHistory hist = new SwerveDodge.InputHistory();
    SwerveDodge.Engine dodge =
        new SwerveDodge.Engine(
            profile.moduleLocations(), profile.maxModuleSpeedMetersPerSec(), cfg, hist);

    double dt = 0.02;
    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    Pose2d pose = new Pose2d(4.0, 4.0, Rotation2d.kZero);
    ChassisSpeeds initVel = new ChassisSpeeds(3.5, 0.0, 0.0);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleStates(initVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    int rbStep = 14;
    int flickStart = rbStep + flickOffsetStepsFromRb;
    int flickEnd = flickStart + 4; // 80 ms brief flick, then thumb releases to (0, 0)!
    double flickRad = Units.degreesToRadians(flickAngleDeg);

    for (int step = 0; step < 54; step++) {
      ChassisSpeeds stickField;
      if (step < Math.min(rbStep, flickStart)) {
        stickField = new ChassisSpeeds(3.5, 0.0, 0.0);
      } else if (step >= flickStart && step < flickEnd) {
        stickField =
            new ChassisSpeeds(maxSpd * Math.cos(flickRad), maxSpd * Math.sin(flickRad), 0.0);
      } else {
        stickField = new ChassisSpeeds(0.0, 0.0, 0.0);
      }
      ChassisSpeeds measField =
          ChassisSpeeds.fromRobotRelativeSpeeds(sp.chassisSpeeds, pose.getRotation());
      hist.record(
          stickField.vxMetersPerSecond,
          stickField.vyMetersPerSecond,
          measField.vxMetersPerSecond,
          measField.vyMetersPerSecond);

      ChassisSpeeds cmdRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(stickField, pose.getRotation());
      Translation2d cor = Translation2d.kZero;
      if (step == rbStep) {
        dodge.start(pose.getRotation());
      }
      if (step >= rbStep && !dodge.isFinished()) {
        ChassisState st =
            new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
        boolean rbHeld = step < rbStep + 2; // 40 ms brief tap!
        SwerveDodge.DodgeStep ds = dodge.step(cmdRobot, st, false, rbHeld);
        cor = ds.centerOfRotationRobot();
        cmdRobot =
            cor.getNorm() > 1e-6
                ? SwerveChassis.toChassisCenterSpeeds(ds.fulcrumSpeedsRobot(), cor)
                : ds.fulcrumSpeedsRobot();
      }

      sp = gen.generate(sp, cmdRobot, dt, 12.0, 1.1, 115.0, null, cor);
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      pose =
          integrateTwist(
              pose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);
    }
    return pose;
  }
}
