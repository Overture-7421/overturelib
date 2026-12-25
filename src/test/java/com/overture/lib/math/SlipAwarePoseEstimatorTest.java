// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.sensors.OverPigeon;
import java.util.Optional;
import org.ejml.simple.SimpleMatrix;
import org.junit.jupiter.api.Test;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

class SlipAwarePoseEstimatorTest {
  private static final double kTrackHalfMeters = 0.28;
  private static final SwerveDriveKinematics kKinematics =
      new SwerveDriveKinematics(
          new Translation2d(kTrackHalfMeters, kTrackHalfMeters),
          new Translation2d(kTrackHalfMeters, -kTrackHalfMeters),
          new Translation2d(-kTrackHalfMeters, kTrackHalfMeters),
          new Translation2d(-kTrackHalfMeters, -kTrackHalfMeters));

  private static SwerveModulePosition[] zeroPositions() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }

  private static void advanceModules(
      SwerveModulePosition[] positions, ChassisVelocities speeds, double dt) {
    SwerveModuleVelocity[] states = kKinematics.toSwerveModuleVelocities(speeds);
    for (int i = 0; i < 4; i++) {
      positions[i] =
          new SwerveModulePosition(
              positions[i].distance + states[i].velocity * dt, states[i].angle);
    }
  }

  @Test
  void mat3MatchesEjmlPropagationInversionAndJosephUpdate() {
    double[] P = {
      0.04, 0.005, -0.002,
      0.005, 0.03, 0.001,
      -0.002, 0.001, 0.01
    };
    double[] QBody = {
      0.002, 0.0004, 0.0,
      0.0004, 0.0015, 0.0,
      0.0, 0.0, 0.0005
    };
    double theta = 0.65;
    double dXw = 0.08;
    double dYw = -0.03;

    double[] outP = new double[9];
    Mat3.propagateCovariance(P, dXw, dYw, Math.cos(theta), Math.sin(theta), QBody, outP);

    SimpleMatrix ejmlP = new SimpleMatrix(3, 3, true, P);
    SimpleMatrix ejmlQ = new SimpleMatrix(3, 3, true, QBody);
    SimpleMatrix F = SimpleMatrix.identity(3);
    F.set(0, 2, -dYw);
    F.set(1, 2, dXw);
    SimpleMatrix R = SimpleMatrix.identity(3);
    R.set(0, 0, Math.cos(theta));
    R.set(0, 1, -Math.sin(theta));
    R.set(1, 0, Math.sin(theta));
    R.set(1, 1, Math.cos(theta));
    SimpleMatrix expectedP =
        F.mult(ejmlP).mult(F.transpose()).plus(R.mult(ejmlQ).mult(R.transpose()));

    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        assertEquals(expectedP.get(r, c), outP[3 * r + c], 1e-12);
      }
    }

    double[] inv = new double[9];
    assertTrue(Mat3.invert(outP, inv));
    SimpleMatrix expectedInv = expectedP.invert();
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        assertEquals(expectedInv.get(r, c), inv[3 * r + c], 1e-11);
      }
    }

    double[] measR = {
      0.01, 0.002, 0.0,
      0.002, 0.02, 0.0,
      0.0, 0.0, 0.05
    };
    double[] S = new double[9];
    double[] SInv = new double[9];
    double[] K = new double[9];
    Mat3.add(outP, measR, S);
    assertTrue(Mat3.invert(S, SInv));
    Mat3.mult(outP, SInv, K);
    double[] postP = new double[9];
    Mat3.josephUpdateIdentityH(outP, K, measR, new double[9], new double[9], new double[9], postP);

    SimpleMatrix ejmlR = new SimpleMatrix(3, 3, true, measR);
    SimpleMatrix ejmlK = expectedP.mult(expectedP.plus(ejmlR).invert());
    SimpleMatrix ikh = SimpleMatrix.identity(3).minus(ejmlK);
    SimpleMatrix expectedPost =
        ikh.mult(expectedP).mult(ikh.transpose()).plus(ejmlK.mult(ejmlR).mult(ejmlK.transpose()));
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        assertEquals(expectedPost.get(r, c), postP[3 * r + c], 1e-12);
      }
    }
  }

  @Test
  void matchesWpilibSwerveDrivePoseEstimatorOnCleanOdometry() {
    SwerveModulePosition[] mods = zeroPositions();
    Rotation2d gyro = Rotation2d.fromDegrees(15.0);
    Pose2d start = new Pose2d(1.2, 2.4, Rotation2d.fromDegrees(-30.0));

    SwerveDrivePoseEstimator wpilib = new SwerveDrivePoseEstimator(kKinematics, gyro, mods, start);
    SlipAwarePoseEstimator slipAware = new SlipAwarePoseEstimator(kKinematics, gyro, mods, start);

    double dt = 0.02;
    double yawRad = gyro.getRadians();
    for (int step = 1; step <= 150; step++) {
      double t = step * dt;
      ChassisVelocities cmd =
          new ChassisVelocities(
              2.2 * Math.cos(0.7 * t), 1.4 * Math.sin(0.9 * t), 0.8 * Math.sin(0.5 * t));
      advanceModules(mods, cmd, dt);
      yawRad += cmd.omega * dt;
      Rotation2d g = new Rotation2d(yawRad);

      Pose2d expected = wpilib.updateWithTime(t, g, mods);
      // No IMU acceleration (NaN) exercises graceful no-IMU degradation as well.
      Pose2d actual = slipAware.updateWithTime(t, g, mods);

      assertEquals(expected.getX(), actual.getX(), 1e-11);
      assertEquals(expected.getY(), actual.getY(), 1e-11);
      assertEquals(expected.getRotation().getRadians(), actual.getRotation().getRadians(), 1e-11);
      assertFalse(slipAware.isSlipping());
    }
  }

  @Test
  void visionPullsBackOdometryDriftAndTrustedHeadingRequiresTwoOrMoreTags() {
    SwerveModulePosition[] mods = zeroPositions();
    Pose2d initial = new Pose2d(2.0, 2.0, Rotation2d.ZERO);
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, mods, initial);

    // Single-tag frames with a 10-degree rotation difference after driving (so odometry has
    // drifted): position is pulled back toward 2.25 while heading stays untouched even if
    // headingTrusted is set true on a 1-tag packet.
    ChassisVelocities forward = new ChassisVelocities(2.0, 0.0, 0.0);
    for (int i = 1; i <= 25; i++) {
      advanceModules(mods, forward, 0.02);
      est.updateWithTime(i * 0.02, Rotation2d.ZERO, mods, 2.0, 0.0);
    }
    double xBeforeVision = est.getEstimatedPosition().getX();
    // Single-tag frames with identical XY (on the driven X axis so Y innovation is 0) and a wild
    // 45-degree rotation: position is pulled forward while heading stays untouched at 0, even
    // though headingTrusted is passed as true on the 1-tag packet.
    Pose2d singleTagPose = new Pose2d(xBeforeVision + 0.25, 2.0, Rotation2d.fromDegrees(45.0));
    for (int k = 0; k < 8; k++) {
      double t = 0.52 + k * 0.02;
      est.updateWithTime(t, Rotation2d.ZERO, mods, 0.0, 0.0);
      assertTrue(
          est.addVisionMeasurement(
              new VisionMeasurement(
                  singleTagPose,
                  t,
                  0,
                  Transform2d.ZERO,
                  1,
                  2.0,
                  0.05,
                  new Translation2d(xBeforeVision + 2.0, 2.0),
                  true,
                  0.0,
                  1.0)));
    }
    assertTrue(est.getEstimatedPosition().getX() > xBeforeVision + 0.08);
    assertEquals(0.0, est.getEstimatedPosition().getRotation().getRadians(), 1e-12);

    // Multi-tag frames (2 tags) with headingTrusted = true DO correct heading.
    Pose2d multiTagPose =
        new Pose2d(est.getEstimatedPosition().getTranslation(), Rotation2d.fromDegrees(4.0));
    for (int k = 0; k < 5; k++) {
      double t = 0.68 + k * 0.02;
      est.updateWithTime(t, Rotation2d.ZERO, mods, 0.0, 0.0);
      assertTrue(
          est.addVisionMeasurement(
              new VisionMeasurement(
                  multiTagPose,
                  t,
                  0,
                  Transform2d.ZERO,
                  2,
                  1.5,
                  0.02,
                  new Translation2d(xBeforeVision + 1.5, 2.0),
                  true,
                  0.0,
                  1.0)));
    }
    assertTrue(est.getEstimatedPosition().getRotation().getDegrees() > 0.05);
  }

  @Test
  void outOfOrderVisionFrameReplaysWithoutErasingNewerVisionMeasurement() {
    SwerveModulePosition[] modsA = zeroPositions();
    SwerveModulePosition[] modsB = zeroPositions();
    Pose2d start = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

    SlipAwarePoseEstimator outOfOrder =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsA, start);
    SlipAwarePoseEstimator inOrder =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsB, start);

    VisionMeasurement earlierFrame =
        new VisionMeasurement(
            new Pose2d(0.45, 0.12, Rotation2d.ZERO),
            0.20,
            0,
            Transform2d.ZERO,
            2,
            2.0,
            0.02,
            new Translation2d(2.5, 0.0),
            false,
            0.0,
            1.0);
    VisionMeasurement newerFrame =
        new VisionMeasurement(
            new Pose2d(0.88, 0.15, Rotation2d.ZERO),
            0.40,
            1,
            Transform2d.ZERO,
            2,
            2.0,
            0.02,
            new Translation2d(2.5, 0.5),
            false,
            0.0,
            1.0);

    // Disable online bias learning so in-order and replayed fusion use identical zero offsets.
    SlipAwarePoseEstimator.Config cfg =
        SlipAwarePoseEstimator.Config.builder()
            .set(PoseEstimatorParam.BoolParam.LEARN_CAMERA_OFFSETS, false)
            .build();
    outOfOrder = new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsA, start, cfg);
    inOrder = new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsB, start, cfg);

    ChassisVelocities drive = new ChassisVelocities(2.0, 0.0, 0.0);
    for (int step = 1; step <= 30; step++) {
      double t = step * 0.02;
      advanceModules(modsA, drive, 0.02);
      advanceModules(modsB, drive, 0.02);
      outOfOrder.updateWithTime(t, Rotation2d.ZERO, modsA, 0.0, 0.0);
      inOrder.updateWithTime(t, Rotation2d.ZERO, modsB, 0.0, 0.0);
      if (step == 10) {
        inOrder.addVisionMeasurement(earlierFrame);
      }
      if (step == 20) {
        inOrder.addVisionMeasurement(newerFrame);
        outOfOrder.addVisionMeasurement(newerFrame);
      }
      if (step == 25) {
        // Arrives 100 ms AFTER newerFrame was already fused!
        assertTrue(outOfOrder.addVisionMeasurement(earlierFrame));
      }
    }

    assertEquals(
        inOrder.getEstimatedPosition().getX(), outOfOrder.getEstimatedPosition().getX(), 1e-9);
    assertEquals(
        inOrder.getEstimatedPosition().getY(), outOfOrder.getEstimatedPosition().getY(), 1e-9);
  }

  @Test
  void slipAndCollisionResidualsInflateUncertaintySoVisionPullsHarder() {
    SwerveModulePosition[] modsQuiet = zeroPositions();
    SwerveModulePosition[] modsSlip = zeroPositions();
    Pose2d start = new Pose2d(1.0, 1.0, Rotation2d.ZERO);

    SlipAwarePoseEstimator quiet =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsQuiet, start);
    SlipAwarePoseEstimator skidding =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsSlip, start);

    // Wheels claim 0 acceleration while IMU sees a 9 m/s^2 lateral shove on skidding.
    for (int step = 1; step <= 10; step++) {
      double t = step * 0.02;
      quiet.updateWithTime(t, Rotation2d.ZERO, modsQuiet, 0.0, 0.0);
      skidding.updateWithTime(t, Rotation2d.ZERO, modsSlip, 0.0, 9.0);
    }

    assertFalse(quiet.isSlipping());
    assertTrue(skidding.isSlipping());
    assertTrue(skidding.getPositionStdDevMeters() > 3.0 * quiet.getPositionStdDevMeters());

    // Vision sees the robot displaced 0.45 m in +Y: the skidding estimator trusts vision much more.
    VisionMeasurement meas =
        new VisionMeasurement(
            new Pose2d(1.0, 1.45, Rotation2d.ZERO),
            0.20,
            0,
            Transform2d.ZERO,
            2,
            2.2,
            0.02,
            new Translation2d(3.2, 1.45),
            false,
            0.0,
            1.0);
    assertTrue(quiet.addVisionMeasurement(meas));
    assertTrue(skidding.addVisionMeasurement(meas));
    assertTrue(
        skidding.getEstimatedPosition().getY() - 1.0
            > 1.5 * (quiet.getEstimatedPosition().getY() - 1.0));
  }

  @Test
  void moderateCorneringResidualDoesNotFalseTriggerButSingleWheelSpinDoesWithoutImu() {
    SwerveModulePosition[] modsNormal = zeroPositions();
    SwerveModulePosition[] modsSpin = zeroPositions();
    Pose2d start = new Pose2d(1.0, 1.0, Rotation2d.ZERO);

    SlipAwarePoseEstimator normal =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsNormal, start);
    SlipAwarePoseEstimator singleWheelSpin =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, modsSpin, start);

    for (int step = 1; step <= 12; step++) {
      double t = step * 0.02;
      // Normal gripping driving with 3.5 m/s^2 finite-diff / brush-tire residual: must not trip.
      normal.updateWithTime(t, Rotation2d.ZERO, modsNormal, 3.5, 0.0);

      // Front-left wheel spins at 3 m/s while other three wheels and gyro are stationary (no IMU).
      modsSpin[0] = new SwerveModulePosition(modsSpin[0].distance + 0.06, Rotation2d.ZERO);
      singleWheelSpin.updateWithTime(t, Rotation2d.ZERO, modsSpin, Double.NaN, Double.NaN);
    }

    assertFalse(normal.isSlipping());
    assertTrue(singleWheelSpin.isSlipping());
    assertTrue(singleWheelSpin.getPositionStdDevMeters() > 2.0 * normal.getPositionStdDevMeters());
  }

  @Test
  void outlierRejectedOnceButConsistentPostCrashFramesTriggerRecovery() {
    SwerveModulePosition[] mods = zeroPositions();
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, mods, Pose2d.ZERO);

    for (int i = 1; i <= 5; i++) {
      est.updateWithTime(i * 0.02, Rotation2d.ZERO, mods, 0.0, 0.0);
    }

    // Wild 3-meter jump: first two frames are rejected by the position gate.
    Pose2d displaced = new Pose2d(3.0, 0.0, Rotation2d.ZERO);
    VisionMeasurement f1 =
        new VisionMeasurement(
            displaced,
            0.04,
            0,
            Transform2d.ZERO,
            2,
            2.0,
            0.03,
            new Translation2d(5.0, 0.0),
            false,
            0.0,
            1.0);
    VisionMeasurement f2 =
        new VisionMeasurement(
            displaced,
            0.06,
            0,
            Transform2d.ZERO,
            2,
            2.0,
            0.03,
            new Translation2d(5.0, 0.0),
            false,
            0.0,
            1.0);
    VisionMeasurement f3 =
        new VisionMeasurement(
            displaced,
            0.08,
            0,
            Transform2d.ZERO,
            2,
            2.0,
            0.03,
            new Translation2d(5.0, 0.0),
            false,
            0.0,
            1.0);

    assertFalse(est.addVisionMeasurement(f1));
    assertEquals(0.0, est.getEstimatedPosition().getX(), 1e-6);
    assertFalse(est.addVisionMeasurement(f2));
    // Third consecutive low-ambiguity frame triggers covariance inflation and relocalizes!
    assertTrue(est.addVisionMeasurement(f3));
    assertTrue(est.getEstimatedPosition().getX() > 2.5);
  }

  @Test
  void learnsMountingOffsetsIndependentlyAcrossThreePlusCamerasWithClampsAndFreeze() {
    SwerveModulePosition[] mods = zeroPositions();
    SlipAwarePoseEstimator.Config cfg =
        SlipAwarePoseEstimator.Config.builder()
            .set(PoseEstimatorParam.DoubleParam.CAMERA_MAX_OFFSET_M, 0.09)
            .build();
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, mods, Pose2d.ZERO, cfg);

    // Four cameras (0..3): cam 0 and cam 1 are accurate, cam 2 has a +0.06 m robot-X bias, and
    // cam 3 has a -0.18 m robot-Y bias (which must clamp at -0.09 m).
    for (int step = 1; step <= 120; step++) {
      double t = step * 0.02;
      Rotation2d heading = Rotation2d.fromDegrees((step * 37.0) % 360.0);
      est.resetPosition(heading, mods, new Pose2d(0.0, 0.0, heading));
      est.updateWithTime(t, heading, mods, 0.0, 0.0);

      double c = heading.getCos();
      double s = heading.getSin();

      // Anchor robot pose at origin with cameras 0 and 1.
      est.addVisionMeasurement(
          new VisionMeasurement(
              new Pose2d(0.0, 0.0, heading),
              t,
              0,
              Transform2d.ZERO,
              3,
              1.2,
              0.01,
              new Translation2d(1.2, 0.0),
              true,
              0.0,
              2.0));
      est.addVisionMeasurement(
          new VisionMeasurement(
              new Pose2d(0.0, 0.0, heading),
              t,
              1,
              Transform2d.ZERO,
              3,
              1.2,
              0.01,
              new Translation2d(0.0, 1.2),
              true,
              0.0,
              2.0));

      // Camera 2 consistently reports robot pose shifted by R(heading) * [0.06, 0].
      est.addVisionMeasurement(
          new VisionMeasurement(
              new Pose2d(c * 0.06, s * 0.06, heading),
              t,
              2,
              Transform2d.ZERO,
              3,
              1.4,
              0.01,
              new Translation2d(-1.4, 0.0),
              true,
              0.0,
              1.0));

      // Camera 3 consistently reports robot pose shifted by R(heading) * [0, -0.11], which is
      // inside the Mahalanobis learning gate as bias adapts and saturates against the -0.09 m
      // clamp.
      est.addVisionMeasurement(
          new VisionMeasurement(
              new Pose2d(-s * -0.11, c * -0.11, heading),
              t,
              3,
              Transform2d.ZERO,
              3,
              1.4,
              0.01,
              new Translation2d(0.0, -1.4),
              true,
              0.0,
              1.0));
    }

    SlipAwarePoseEstimator.CameraOffset off0 = est.getLearnedCameraOffset(0);
    SlipAwarePoseEstimator.CameraOffset off2 = est.getLearnedCameraOffset(2);
    SlipAwarePoseEstimator.CameraOffset off3 = est.getLearnedCameraOffset(3);

    assertEquals(0.0, off0.xMeters(), 0.02);
    assertTrue(off2.xMeters() > 0.04 && off2.xMeters() <= 0.09);
    assertEquals(-0.09, off3.yMeters(), 0.01);

    // Resetting robot position preserves learned camera offsets; explicit reset clears them.
    est.resetPosition(Rotation2d.ZERO, mods, new Pose2d(5.0, 5.0, Rotation2d.ZERO));
    assertEquals(off2.xMeters(), est.getLearnedCameraOffset(2).xMeters(), 1e-12);

    est.resetLearnedCameraOffsets();
    assertEquals(0.0, est.getLearnedCameraOffset(2).xMeters(), 1e-12);
    assertEquals(0.0, est.getLearnedCameraOffset(3).yMeters(), 1e-12);
  }

  @Test
  void sampleAtInterpolatesAndHandlesResetSemantics() {
    SwerveModulePosition[] mods = zeroPositions();
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, mods, Pose2d.ZERO);

    assertEquals(Optional.empty(), est.sampleAt(0.5));

    est.updateWithTime(1.0, Rotation2d.ZERO, mods, 0.0, 0.0);
    advanceModules(mods, new ChassisVelocities(2.0, 0.0, 0.0), 1.0);
    est.updateWithTime(2.0, Rotation2d.fromDegrees(90.0), mods, 0.0, 0.0);

    Optional<Pose2d> mid = est.sampleAt(1.5);
    assertTrue(mid.isPresent());
    assertEquals(45.0, mid.get().getRotation().getDegrees(), 1e-6);

    // SE(2) arc of 2.0 m subtending pi/2 radians has chord X = 2 * sin(pi/2) / (pi/2) = 4 / pi.
    double expectedArcX = 4.0 / Math.PI;
    est.resetRotation(Rotation2d.fromDegrees(-90.0));
    assertEquals(expectedArcX, est.getEstimatedPosition().getX(), 1e-6);
    assertEquals(-90.0, est.getEstimatedPosition().getRotation().getDegrees(), 1e-6);
    // Post-reset snapshot is seeded at t = 2.0 so same-loop vision measurements are not dropped.
    assertEquals(-90.0, est.sampleAt(2.0).orElseThrow().getRotation().getDegrees(), 1e-6);

    est.resetTranslation(new Translation2d(4.5, -1.2));
    assertEquals(4.5, est.getEstimatedPosition().getX(), 1e-6);
    assertEquals(-1.2, est.getEstimatedPosition().getY(), 1e-6);
    assertEquals(-90.0, est.getEstimatedPosition().getRotation().getDegrees(), 1e-6);
  }

  @Test
  void configCopyIsIndependentAndOverPigeonGravityMathCancelsStaticTilt() {
    SlipAwarePoseEstimator.Config.Builder builder =
        SlipAwarePoseEstimator.Config.builder()
            .set(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2, 4.2)
            .set(PoseEstimatorParam.BoolParam.IMU_VELOCITY_BLEND_ENABLED, true);
    SlipAwarePoseEstimator.Config original = builder.build();

    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(
            kKinematics, Rotation2d.ZERO, zeroPositions(), Pose2d.ZERO, original);

    builder
        .set(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2, 1.0)
        .set(PoseEstimatorParam.BoolParam.IMU_VELOCITY_BLEND_ENABLED, false);

    assertEquals(
        4.2,
        est.getConfigSnapshot().get(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2),
        1e-12);
    assertTrue(
        est.getConfigSnapshot().get(PoseEstimatorParam.BoolParam.IMU_VELOCITY_BLEND_ENABLED));

    // Stationary tilted robot: raw accelerometer reads +0.25 g on X, gravity vector also reads
    // +0.25 g -> gravity-compensated linear acceleration is 0 m/s^2.
    assertEquals(0.0, OverPigeon.subtractGravityMetersPerSecondSquared(0.25, 0.25), 1e-12);
    assertEquals(
        OverPigeon.kStandardGravityMetersPerSecondSquared,
        OverPigeon.subtractGravityMetersPerSecondSquared(1.25, 0.25),
        1e-12);
  }

  @Test
  void disabledPoseEstimatorInflatesOdometryNoiseAndSnapsFasterToVision() {
    SwerveModulePosition[] zero = zeroPositions();
    SlipAwarePoseEstimator enabledEst =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, zero, new Pose2d());
    SlipAwarePoseEstimator disabledEst =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, zero, new Pose2d());
    disabledEst.setDisabled(true);

    for (int i = 1; i <= 15; i++) {
      double t = i * 0.02;
      enabledEst.updateWithTime(t, Rotation2d.ZERO, zero, 0.0, 0.0);
      disabledEst.updateWithTime(t, Rotation2d.ZERO, zero, 0.0, 0.0);
    }
    assertTrue(disabledEst.getPositionStdDevMeters() > enabledEst.getPositionStdDevMeters() * 2.5);

    VisionMeasurement startTag =
        new VisionMeasurement(
            new Pose2d(0.40, 0.0, Rotation2d.ZERO),
            0.28,
            0,
            new Transform2d(),
            2,
            2.0,
            0.05,
            new Translation2d(2.0, 0.0),
            true,
            0.0,
            1.0);
    enabledEst.addVisionMeasurement(startTag);
    disabledEst.addVisionMeasurement(startTag);
    assertTrue(
        disabledEst.getEstimatedPosition().getX() > enabledEst.getEstimatedPosition().getX());
  }

  @Test
  void highRateSubStepsWithSparseImuAndUnevenDtDoNotCauseFalseSlip() {
    SwerveModulePosition[] positions = zeroPositions();
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, positions, new Pose2d());

    // Simulate 250 Hz sub-steps with uneven dt (1 ms / 4 ms / 4 ms / 4 ms / 7 ms) where IMU accel
    // is NaN on the first 4 sub-steps and finite on the 5th, during constant acceleration (2
    // m/s^2).
    double[] subDts = {0.001, 0.004, 0.004, 0.004, 0.007};
    double t = 0.0;
    double vx = 0.0;
    double accelX = 2.0;
    for (int cycle = 0; cycle < 40; cycle++) {
      for (int sub = 0; sub < subDts.length; sub++) {
        double dt = subDts[sub];
        t += dt;
        // Advance using trapezoidal average speed over the sub-step.
        double vxNext = vx + accelX * dt;
        double vxAvg = 0.5 * (vx + vxNext);
        vx = vxNext;
        advanceModules(positions, new ChassisVelocities(vxAvg, 0.0, 0.0), dt);
        double imuAx = (sub == subDts.length - 1) ? accelX : Double.NaN;
        double imuAy = (sub == subDts.length - 1) ? 0.0 : Double.NaN;
        est.updateWithTime(t, Rotation2d.ZERO, positions, imuAx, imuAy);
      }
    }
    assertTrue(
        est.getSlipMagnitudeMetersPerSecondSquared() < 0.5,
        "Expected low slip residual under uneven sparse-IMU sub-steps, got "
            + est.getSlipMagnitudeMetersPerSecondSquared());
    assertFalse(est.isSlipping());

    // Now inject a true wheel-spin vs IMU mismatch: wheels accelerate at 10 m/s^2 while IMU reads
    // 0.
    for (int cycle = 0; cycle < 25; cycle++) {
      for (int sub = 0; sub < subDts.length; sub++) {
        double dt = subDts[sub];
        t += dt;
        vx += 10.0 * dt;
        advanceModules(positions, new ChassisVelocities(vx, 0.0, 0.0), dt);
        double imuAx = (sub == subDts.length - 1) ? 0.0 : Double.NaN;
        double imuAy = (sub == subDts.length - 1) ? 0.0 : Double.NaN;
        est.updateWithTime(t, Rotation2d.ZERO, positions, imuAx, imuAy);
      }
    }
    assertTrue(
        est.isSlipping(),
        "Expected true wheel-spin vs IMU mismatch to trigger slip, slipMag="
            + est.getSlipMagnitudeMetersPerSecondSquared());
  }
}
