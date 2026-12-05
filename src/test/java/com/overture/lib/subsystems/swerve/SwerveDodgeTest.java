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
      double peakSignedDodgeMeters,
      double finalSignedCrossTrackMeters,
      double forwardProgressMeters,
      double totalRotationDeg,
      double peakRumble,
      int arcEndStep) {}

  /**
   * Simulates driving along an arbitrary field travel direction {@code travelAngle} with arbitrary
   * initial robot heading {@code startHeading}, holding RB for {@code rbHoldSteps}, and flicking
   * the 2D field-oriented Right Stick {@code fieldFlickVector} on steps {@code [1..4]}.
   */
  private static SimResult simulateFieldDodge(
      Rotation2d travelAngle,
      Rotation2d startHeading,
      Translation2d fieldFlickVector,
      int rbHoldSteps,
      double initialSpeedMps) {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge = new SwerveDodge.Engine(profile.maxModuleSpeedMetersPerSec(), cfg);

    double dt = 0.02;
    Translation2d startPos = new Translation2d(4.0, 4.035);
    Pose2d pose = new Pose2d(startPos, startHeading);
    Translation2d f = new Translation2d(travelAngle.getCos(), travelAngle.getSin());
    double flickNorm = fieldFlickVector.getNorm();
    Translation2d unitFlick =
        flickNorm > 1e-6 ? fieldFlickVector.div(flickNorm) : new Translation2d(0.0, 1.0);
    // Expected dodge normal on the side of f where fieldFlickVector points:
    Translation2d nLeft = new Translation2d(-f.getY(), f.getX());
    double sign =
        (unitFlick.getX() * nLeft.getX() + unitFlick.getY() * nLeft.getY()) >= 0.0 ? 1.0 : -1.0;
    Translation2d expectedDodgeAxis = initialSpeedMps > 0.1 ? nLeft.times(sign) : unitFlick;

    ChassisSpeeds initRobotVel =
        ChassisSpeeds.fromFieldRelativeSpeeds(
            initialSpeedMps * f.getX(), initialSpeedMps * f.getY(), 0.0, startHeading);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initRobotVel,
            kin.toSwerveModuleStates(initRobotVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    dodge.start(pose.getRotation());

    double peakSigned = 0.0;
    double unwrappedYaw = 0.0;
    Rotation2d prevRot = pose.getRotation();
    double peakRumble = 0.0;
    boolean wasArcing = false;
    int arcEndStep = -1;

    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    double stickSpd = initialSpeedMps > 0.1 ? maxSpd : 0.0;

    for (int step = 0; step < 110; step++) {
      boolean rbHeld = step < rbHoldSteps;
      Translation2d stick = (step >= 1 && step <= 4) ? fieldFlickVector : Translation2d.kZero;
      ChassisSpeeds driverField = new ChassisSpeeds(stickSpd * f.getX(), stickSpd * f.getY(), 0.0);
      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(driverField, pose.getRotation());
      ChassisState state =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);

      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, stick, state, rbHeld);
      peakRumble = Math.max(peakRumble, ds.rumbleIntensity());
      if (ds.active()) {
        wasArcing = true;
      } else if (wasArcing && arcEndStep < 0) {
        arcEndStep = step;
      }

      sp = gen.generate(sp, ds.speedsRobot(), dt, 12.0, 1.1, 115.0, null, Translation2d.kZero);
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      pose =
          integrateTwist(
              pose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);

      unwrappedYaw +=
          Math.atan2(
              pose.getRotation().minus(prevRot).getSin(),
              pose.getRotation().minus(prevRot).getCos());
      prevRot = pose.getRotation();

      Translation2d rel = pose.getTranslation().minus(startPos);
      double signedLat =
          rel.getX() * expectedDodgeAxis.getX() + rel.getY() * expectedDodgeAxis.getY();
      if (signedLat > peakSigned) {
        peakSigned = signedLat;
      }
    }

    Translation2d finalRel = pose.getTranslation().minus(startPos);
    double finalLat =
        finalRel.getX() * expectedDodgeAxis.getX() + finalRel.getY() * expectedDodgeAxis.getY();
    double fwdProg = finalRel.getX() * f.getX() + finalRel.getY() * f.getY();

    return new SimResult(
        pose,
        peakSigned,
        finalLat,
        fwdProg,
        Math.abs(Units.radiansToDegrees(unwrappedYaw)),
        peakRumble,
        arcEndStep);
  }

  @Test
  void holdingRbWithCenteredRightStickPassesLeftStickDrivingThroughAndSuppressesSpin() {
    ChassisProfile profile = shelbyProfile();
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge = new SwerveDodge.Engine(profile.maxModuleSpeedMetersPerSec(), cfg);

    Pose2d pose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
    ChassisSpeeds driving = new ChassisSpeeds(3.8, 1.4, 2.5);
    dodge.start(pose.getRotation());

    for (int step = 0; step < 25; step++) {
      ChassisState st = new ChassisState(pose, driving, new ChassisAccels(), 0.02, step * 0.02);
      SwerveDodge.DodgeStep ds = dodge.step(driving, Translation2d.kZero, st, true);
      assertFalse(ds.active());
      assertFalse(ds.finished());
      assertEquals(0.0, ds.rumbleIntensity(), 1e-9);
      assertEquals(driving.vxMetersPerSecond, ds.speedsRobot().vxMetersPerSecond, 1e-9);
      assertEquals(driving.vyMetersPerSecond, ds.speedsRobot().vyMetersPerSecond, 1e-9);
      assertEquals(0.0, ds.speedsRobot().omegaRadiansPerSecond, 1e-9);
    }
  }

  @Test
  void blueAllianceFullHoldDodgesLeftAndReturnsToOriginalLineRotated180Deg() {
    // Blue moving straight ahead (+X), flick Left (0, +1) while holding RB for the full arc:
    SimResult fullHold =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 1.0), 110, 3.8);

    assertTrue(
        fullHold.peakSignedDodgeMeters() > 1.05,
        "Expected >1.05 m peak left dodge, got " + fullHold.peakSignedDodgeMeters());
    assertEquals(
        0.0,
        fullHold.finalSignedCrossTrackMeters(),
        0.07,
        "Keeping RB held must return robot to the original travel line");
    assertEquals(
        180.0,
        fullHold.totalRotationDeg(),
        7.0,
        "Keeping RB held must complete a 180 deg rotation");
    assertTrue(fullHold.forwardProgressMeters() > 3.5);
    assertEquals(0.85, fullHold.peakRumble(), 1e-6);
  }

  @Test
  void proportionalFlickStrengthFavorsShortDodgesWhileStillReturningToLine() {
    SimResult light =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 0.20), 110, 3.8);
    SimResult medium =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 0.56), 110, 3.8);
    SimResult strong =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 1.00), 110, 3.8);

    assertTrue(light.peakSignedDodgeMeters() < medium.peakSignedDodgeMeters());
    assertTrue(
        medium.peakSignedDodgeMeters() < 0.62,
        "A 56% flick should stay near the short dodge width, got "
            + medium.peakSignedDodgeMeters());
    assertTrue(
        medium.peakSignedDodgeMeters() + 0.20 < strong.peakSignedDodgeMeters(),
        "Medium="
            + medium.peakSignedDodgeMeters()
            + " vs Strong="
            + strong.peakSignedDodgeMeters());
    assertEquals(0.0, light.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(0.0, medium.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(0.0, strong.finalSignedCrossTrackMeters(), 0.07);
  }

  @Test
  void fullDodgeWidthRequiresAtLeastNinetyPercentFlick() {
    SimResult belowFull =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 0.89), 110, 3.8);
    SimResult atFull =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 0.90), 110, 3.8);
    SimResult aboveFull =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 1.00), 110, 3.8);

    assertTrue(belowFull.peakSignedDodgeMeters() < atFull.peakSignedDodgeMeters());
    assertEquals(
        aboveFull.peakSignedDodgeMeters(),
        atFull.peakSignedDodgeMeters(),
        1e-9,
        "A 90% flick should already reach full dodge width");
    assertEquals(0.0, belowFull.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(0.0, atFull.finalSignedCrossTrackMeters(), 0.07);
  }

  @Test
  void releasingRbNearApexStopsDodgeAndPerformsCleanLaneChange() {
    // Release RB around the apex (~step 40 = 0.80 s) instead of holding for return:
    SimResult laneChange =
        simulateFieldDodge(
            Rotation2d.kZero, Rotation2d.kZero, new Translation2d(0.0, 1.0), 40, 3.8);

    assertEquals(40, laneChange.arcEndStep());
    assertTrue(
        laneChange.finalSignedCrossTrackMeters() > 0.85,
        "Releasing RB mid-dodge must stay in the new shifted lane, got "
            + laneChange.finalSignedCrossTrackMeters());
  }

  @Test
  void generalizesAcrossRedAllianceBackwardSidewaysAndDiagonalTravel() {
    // 1. Red Alliance driving "ahead" from Red DS (-X in field) + flicking Red-Left (0, -1):
    SimResult redAheadLeft =
        simulateFieldDodge(
            Rotation2d.fromDegrees(180.0),
            Rotation2d.fromDegrees(180.0),
            new Translation2d(0.0, -1.0),
            110,
            3.8);
    assertTrue(
        redAheadLeft.finalPose().getY() < 4.035 + 0.07
            && redAheadLeft.peakSignedDodgeMeters() > 1.05,
        "Red ahead + Red-Left flick must bulge -Y (Red Left) and return to line");
    assertEquals(0.0, redAheadLeft.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(180.0, redAheadLeft.totalRotationDeg(), 7.0);

    // 2. Blue Alliance driving BACKWARD toward Blue DS (-X) + flicking Blue-Left (0, +1):
    // Must STILL dodge toward Blue-Left (+Y), NOT inverted to -Y!
    SimResult blueBackwardFlickLeft =
        simulateFieldDodge(
            Rotation2d.fromDegrees(180.0), Rotation2d.kZero, new Translation2d(0.0, 1.0), 40, 3.8);
    assertTrue(
        blueBackwardFlickLeft.finalPose().getY() > 4.035 + 0.85,
        "Driving backward on Blue + flicking Blue-Left must dodge +Y (Blue Left), got y="
            + blueBackwardFlickLeft.finalPose().getY());

    // 3. Driving SIDEWAYS (-Y) + flicking UPFIELD (+X, 0):
    SimResult sidewaysFlickUpfield =
        simulateFieldDodge(
            Rotation2d.fromDegrees(-90.0),
            Rotation2d.fromDegrees(25.0),
            new Translation2d(1.0, 0.0),
            110,
            3.8);
    assertTrue(sidewaysFlickUpfield.peakSignedDodgeMeters() > 1.05);
    assertEquals(0.0, sidewaysFlickUpfield.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(180.0, sidewaysFlickUpfield.totalRotationDeg(), 7.0);

    // 4. Driving DIAGONALLY (37 deg) with off-axis robot heading (-115 deg):
    SimResult diagonal =
        simulateFieldDodge(
            Rotation2d.fromDegrees(37.0),
            Rotation2d.fromDegrees(-115.0),
            new Translation2d(-0.6, 0.8),
            110,
            3.8);
    assertTrue(diagonal.peakSignedDodgeMeters() > 1.05);
    assertEquals(0.0, diagonal.finalSignedCrossTrackMeters(), 0.07);
    assertEquals(180.0, diagonal.totalRotationDeg(), 7.0);
  }

  @Test
  void holdingRbAllowsChainedDodgesAndMidDodgeFlickCancellation() {
    ChassisProfile profile = shelbyProfile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(profile, kin);
    SwerveDodge.Config cfg = new SwerveDodge.Config();
    SwerveDodge.Engine dodge = new SwerveDodge.Engine(profile.maxModuleSpeedMetersPerSec(), cfg);

    double dt = 0.02;
    Pose2d pose = new Pose2d(1.0, 4.0, Rotation2d.kZero);
    double maxSpd = profile.maxModuleSpeedMetersPerSec();
    ChassisSpeeds initVel = new ChassisSpeeds(3.8, 0.0, 0.0);
    SwerveSetpoint sp =
        new SwerveSetpoint(
            initVel,
            kin.toSwerveModuleStates(initVel),
            new double[4],
            new double[4],
            new double[] {166.9, 166.9, 166.9, 166.9},
            0.0);

    dodge.start(pose.getRotation());
    // Flick Left (+Y) at steps [1..3], then MID-DODGE at step 22 snap Right (-Y) [22..25] to
    // cancel the Left dodge and cut Right instead!
    double yAtCancel = 4.0;
    double minYAfterCancel = Double.POSITIVE_INFINITY;
    double cancelFrameRumble = 0.0;
    for (int step = 0; step < 115; step++) {
      Translation2d stick = Translation2d.kZero;
      if (step >= 1 && step <= 3) {
        stick = new Translation2d(0.0, 1.0);
      } else if (step >= 22 && step <= 25) {
        stick = new Translation2d(0.0, -1.0);
      }
      ChassisSpeeds driverRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(
              new ChassisSpeeds(maxSpd, 0.0, 0.0), pose.getRotation());
      ChassisState st =
          new ChassisState(pose, sp.chassisSpeeds, new ChassisAccels(), dt, step * dt);
      SwerveDodge.DodgeStep ds = dodge.step(driverRobot, stick, st, true);
      assertFalse(ds.finished());
      if (step == 22) {
        yAtCancel = pose.getY();
        cancelFrameRumble = ds.rumbleIntensity();
      }
      sp = gen.generate(sp, ds.speedsRobot(), dt, 12.0, 1.1, 115.0, null, Translation2d.kZero);
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      pose =
          integrateTwist(
              pose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);
      if (step > 22) {
        minYAfterCancel = Math.min(minYAfterCancel, pose.getY());
      }
    }

    assertEquals(0.85, cancelFrameRumble, 1e-6);
    assertTrue(yAtCancel > 4.0 + 0.40, "Expected Left progress before cancel, got " + yAtCancel);
    assertTrue(
        minYAfterCancel < yAtCancel - 0.90,
        "Mid-dodge Right flick must cancel Left dodge and swing Right, min="
            + minYAfterCancel
            + " vs cancel="
            + yAtCancel);
  }
}
