// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static com.overture.lib.testing.GoldenAssertions.assertMatchesGolden;
import static com.overture.lib.testing.GoldenAssertions.fmt;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

/**
 * Golden characterization test for {@link SlipAwarePoseEstimator}: a 20-second wheel/gyro/IMU
 * stream with slip episodes, IMU velocity blending, and 30 vision measurements (multi-tag,
 * single-tag, MegaTag2 with yaw latency, out-of-order delayed frames, camera bias, and outliers).
 */
class PoseEstimatorGoldenTest {
  private static final double kTol = 1e-12;

  @Test
  void matchesGolden20SecondSlipAndVisionStream() {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    SwerveDriveKinematics kinematics =
        new SwerveDriveKinematics(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty));

    SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };

    SlipAwarePoseEstimator.Config cfg = new SlipAwarePoseEstimator.Config();
    Pose2d startPose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(15.0));
    SlipAwarePoseEstimator estimator =
        new SlipAwarePoseEstimator(kinematics, Rotation2d.kZero, positions, startPose, cfg);

    Transform2d cam0Transform = new Transform2d(0.28, 0.12, Rotation2d.fromDegrees(5.0));
    Transform2d cam1Transform = new Transform2d(-0.30, -0.05, Rotation2d.fromDegrees(175.0));
    Translation2d tagClusterA = new Translation2d(8.2, 4.1);
    Translation2d tagClusterB = new Translation2d(0.4, 3.5);

    List<String> rows = new ArrayList<>();
    rows.add(
        "tag,t,x,y,theta,pos_std,hdg_std,slip_mag,slipping,accepted,rejected,fused,bias0_x,bias0_y,bias0_yaw");

    double dt = 0.02;
    double trueX = startPose.getX();
    double trueY = startPose.getY();
    double trueTheta = startPose.getRotation().getRadians();
    double gyroRad = 0.0;
    double prevVx = 0.0;
    double prevVy = 0.0;
    int visionCount = 0;

    // Store true pose history for constructing delayed vision observations.
    double[] histT = new double[1005];
    double[] histX = new double[1005];
    double[] histY = new double[1005];
    double[] histTheta = new double[1005];

    for (int step = 0; step < 1000; step++) {
      double t = 1.0 + step * dt;
      // Rich smooth trajectory: accelerate, slalom, spin, decelerate, cruise.
      double vx = 1.8 * Math.sin(0.35 * step * dt) + 1.2 * Math.min(1.0, step / 40.0);
      double vy = 1.1 * Math.cos(0.50 * step * dt);
      double omega = 0.9 * Math.sin(0.28 * step * dt);

      // Integrate ground truth in field frame.
      double cosT = Math.cos(trueTheta);
      double sinT = Math.sin(trueTheta);
      trueX += (vx * cosT - vy * sinT) * dt;
      trueY += (vx * sinT + vy * cosT) * dt;
      trueTheta += omega * dt;
      gyroRad += omega * dt;

      histT[step] = t;
      histX[step] = trueX;
      histY[step] = trueY;
      histTheta[step] = trueTheta;

      // Robot-frame true linear acceleration (including centripetal term).
      double axTrue = (vx - prevVx) / dt - omega * vy;
      double ayTrue = (vy - prevVy) / dt + omega * vx;
      prevVx = vx;
      prevVy = vy;

      // Two wheel-slip episodes: wheels read inflated/skewed velocities while IMU reads truth.
      boolean slipEpisode1 = step >= 180 && step < 230;
      boolean slipEpisode2 = step >= 560 && step < 610;
      ChassisSpeeds wheelSpeeds =
          new ChassisSpeeds(
              slipEpisode1 ? vx * 1.65 : vx,
              slipEpisode2 ? vy * 1.55 + 0.45 : vy,
              slipEpisode1 ? omega * 1.3 : omega);
      SwerveModuleState[] modVels = kinematics.toSwerveModuleStates(wheelSpeeds);
      for (int i = 0; i < 4; i++) {
        double slipExtra = (slipEpisode2 && i == 0) ? 0.55 : 0.0;
        positions[i] =
            new SwerveModulePosition(
                positions[i].distanceMeters + (modVels[i].speedMetersPerSecond + slipExtra) * dt,
                modVels[i].angle);
      }

      estimator.updateWithTime(t, new Rotation2d(gyroRad), positions, axTrue, ayTrue);

      // Inject 30 vision measurements across the 20s stream (every 30 ticks starting at step 30).
      if (step >= 30 && step % 30 == 0 && visionCount < 30) {
        int delaySteps = (visionCount % 4 == 2) ? 4 : (visionCount % 3 == 1 ? 2 : 1);
        int refIdx = Math.max(0, step - delaySteps);
        double obsT = histT[refIdx];
        double ox = histX[refIdx];
        double oy = histY[refIdx];
        double oth = histTheta[refIdx];

        VisionMeasurement vm;
        if (visionCount == 5 || visionCount == 17) {
          // Extreme outlier -> should be rejected by Mahalanobis gate.
          vm =
              new VisionMeasurement(
                  new Pose2d(ox + 3.5, oy - 2.8, new Rotation2d(oth + 1.4)),
                  obsT,
                  0,
                  cam0Transform,
                  1,
                  5.2,
                  0.45,
                  tagClusterA,
                  true,
                  0.0,
                  1.0);
        } else if (visionCount % 2 == 0) {
          // Camera 0: multi-tag, heading trusted, small consistent +3cm/+1.5cm robot-frame bias.
          double bx = 0.03 * Math.cos(oth) - 0.015 * Math.sin(oth);
          double by = 0.03 * Math.sin(oth) + 0.015 * Math.cos(oth);
          vm =
              new VisionMeasurement(
                  new Pose2d(ox + bx, oy + by, new Rotation2d(oth + 0.008)),
                  obsT,
                  0,
                  cam0Transform,
                  2 + (visionCount % 2),
                  2.4 + 0.1 * (visionCount % 5),
                  0.02,
                  tagClusterA,
                  true,
                  0.0,
                  1.0);
        } else {
          // Camera 1: MegaTag2 style (heading not trusted, yaw latency 35ms).
          vm =
              new VisionMeasurement(
                  new Pose2d(ox - 0.02, oy + 0.015, new Rotation2d(oth)),
                  obsT,
                  1,
                  cam1Transform,
                  2,
                  3.1,
                  0.0,
                  tagClusterB,
                  false,
                  0.035,
                  0.85);
        }
        boolean fused = estimator.addVisionMeasurement(vm);
        visionCount++;
        recordRow(rows, "vis_" + visionCount, t, estimator, fused);
      }

      if (step % 25 == 0
          || step == 195
          || step == 215
          || step == 580
          || step == 595
          || step == 999) {
        recordRow(rows, "step_" + step, t, estimator, false);
      }
    }

    // Exercise historical pose sampling at 5 timestamps.
    double[] sampleTimes = {20.2, 20.5, 20.75, 20.91, 20.98};
    for (int i = 0; i < sampleTimes.length; i++) {
      Optional<Pose2d> sampled = estimator.sampleAt(sampleTimes[i]);
      Pose2d p = sampled.orElse(new Pose2d(Double.NaN, Double.NaN, Rotation2d.kZero));
      rows.add(
          String.join(
              ",",
              "sample_" + i,
              fmt(sampleTimes[i]),
              fmt(p.getX()),
              fmt(p.getY()),
              fmt(p.getRotation().getRadians()),
              "0",
              "0",
              "0",
              "false",
              String.valueOf(estimator.getAcceptedVisionMeasurements()),
              String.valueOf(estimator.getRejectedVisionMeasurements()),
              String.valueOf(sampled.isPresent()),
              fmt(estimator.getLearnedCameraOffset(1).xMeters()),
              fmt(estimator.getLearnedCameraOffset(1).yMeters()),
              fmt(estimator.getLearnedCameraOffset(1).yawRadians())));
    }

    assertMatchesGolden("pose_estimator_golden.csv", rows, kTol);
  }

  private static void recordRow(
      List<String> rows, String tag, double t, SlipAwarePoseEstimator est, boolean fused) {
    Pose2d p = est.getEstimatedPosition();
    SlipAwarePoseEstimator.CameraOffset b0 = est.getLearnedCameraOffset(0);
    rows.add(
        String.join(
            ",",
            tag,
            fmt(t),
            fmt(p.getX()),
            fmt(p.getY()),
            fmt(p.getRotation().getRadians()),
            fmt(est.getPositionStdDevMeters()),
            fmt(est.getHeadingStdDevRadians()),
            fmt(est.getSlipMagnitudeMetersPerSecondSquared()),
            String.valueOf(est.isSlipping()),
            String.valueOf(est.getAcceptedVisionMeasurements()),
            String.valueOf(est.getRejectedVisionMeasurements()),
            String.valueOf(fused),
            fmt(b0.xMeters()),
            fmt(b0.yMeters()),
            fmt(b0.yawRadians())));
  }
}
