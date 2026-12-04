// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;

/** Limelight adapter for {@link VisionCamera} owning IMU mode, throttling, and MT1/MT2 polling. */
final class LimelightVisionCamera implements VisionCamera {
  private static final int kDisabledThrottleFrames = 200;
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];
  private static final OverVision.RawTagObservation[] kEmptyFiducials =
      new OverVision.RawTagObservation[0];

  private final AprilTagFieldLayout tagLayout;
  private final OverVision.LimelightSource source;
  private final LimelightMode mode;
  private final double yawLatencySeconds;
  private final double imuAssistAlpha;

  private Transform3d lastPushedTransform;
  private boolean lastRobotEnabled;
  private int lastThrottle = -1;
  private double lastConsumedTimestampSeconds = Double.NaN;

  LimelightVisionCamera(
      String cameraName,
      AprilTagFieldLayout tagLayout,
      LimelightMode mode,
      double yawLatencySeconds,
      double imuAssistAlpha,
      Transform3d initialRobotToCamera,
      boolean initialRobotEnabled,
      OverVision.LimelightSource source) {
    this.tagLayout = Objects.requireNonNull(tagLayout, "tagLayout");
    this.source =
        source != null ? source : new HardwareLimelightSource(Objects.requireNonNull(cameraName));
    this.mode = Objects.requireNonNull(mode, "mode");
    this.yawLatencySeconds = yawLatencySeconds;
    this.imuAssistAlpha = imuAssistAlpha;
    this.lastRobotEnabled = initialRobotEnabled;

    pushCameraPose(Objects.requireNonNull(initialRobotToCamera, "initialRobotToCamera"));
    this.source.setImuMode(initialRobotEnabled ? 4 : 1);
    this.source.setImuAssistAlpha(imuAssistAlpha);
  }

  @Override
  public PollResult poll(Context ctx) {
    if (!ctx.robotToCamera().equals(lastPushedTransform)) {
      pushCameraPose(ctx.robotToCamera());
    }
    if (ctx.robotEnabled() != lastRobotEnabled) {
      source.setImuMode(ctx.robotEnabled() ? 4 : 1);
      source.setImuAssistAlpha(imuAssistAlpha);
      lastRobotEnabled = ctx.robotEnabled();
    }
    int wantedThrottle = ctx.throttleWhenDisabled() ? kDisabledThrottleFrames : 0;
    if (wantedThrottle != lastThrottle) {
      source.setThrottle(wantedThrottle);
      lastThrottle = wantedThrottle;
    }

    source.setRobotOrientation(ctx.estimatedPose().getRotation().getDegrees());

    if (mode == LimelightMode.MEGA_TAG_2 && ctx.robotEnabled()) {
      OverVision.LimelightFrame mt1 = source.getMegaTag1();
      WatchdogReading watchdog =
          mt1 != null
              ? new WatchdogReading(mt1.pose(), mt1.timestampSeconds(), mt1.tagCount())
              : null;
      OverVision.LimelightFrame mt2 = source.getMegaTag2();
      if (mt2 == null || mt2.tagCount() <= 0) {
        return new PollResult(List.of(), watchdog, true);
      }
      if (mt2.timestampSeconds() <= 0.0
          || Double.compare(mt2.timestampSeconds(), lastConsumedTimestampSeconds) == 0) {
        return new PollResult(List.of(), watchdog, false);
      }
      lastConsumedTimestampSeconds = mt2.timestampSeconds();
      return new PollResult(List.of(toObservation(mt2, false, yawLatencySeconds)), watchdog, false);
    }

    OverVision.LimelightFrame mt1 = source.getMegaTag1();
    if (mt1 == null || mt1.tagCount() <= 0) {
      return PollResult.NO_TAGS;
    }
    if (mt1.timestampSeconds() <= 0.0
        || Double.compare(mt1.timestampSeconds(), lastConsumedTimestampSeconds) == 0) {
      return PollResult.EMPTY;
    }
    lastConsumedTimestampSeconds = mt1.timestampSeconds();
    return new PollResult(List.of(toObservation(mt1, mt1.tagCount() >= 2, 0.0)), null, false);
  }

  private Observation toObservation(
      OverVision.LimelightFrame frame, boolean headingTrusted, double yawLag) {
    OverVision.RawTagObservation[] fids = frame.fiducials();
    double sumX = 0.0;
    double sumY = 0.0;
    int knownTags = 0;
    double ambiguitySum = 0.0;
    int ambiguityCount = 0;

    List<Pose3d> tagPoses3d =
        (fids != null && fids.length > 0) ? new ArrayList<>(fids.length) : List.of();
    if (fids != null) {
      for (OverVision.RawTagObservation fid : fids) {
        Optional<Pose3d> tagPoseOpt = tagLayout.getTagPose(fid.id());
        if (tagPoseOpt.isPresent()) {
          Pose3d tagPose = tagPoseOpt.get();
          tagPoses3d.add(tagPose);
          sumX += tagPose.getX();
          sumY += tagPose.getY();
          knownTags++;
        }
        if (Double.isFinite(fid.ambiguity()) && fid.ambiguity() >= 0.0) {
          ambiguitySum += fid.ambiguity();
          ambiguityCount++;
        }
      }
    }
    Translation2d centroid =
        knownTags > 0 ? new Translation2d(sumX / knownTags, sumY / knownTags) : null;
    double ambiguity = ambiguityCount > 0 ? ambiguitySum / ambiguityCount : 0.0;
    return new Observation(
        frame.pose(),
        frame.timestampSeconds(),
        frame.tagCount(),
        frame.avgTagDistMeters(),
        ambiguity,
        centroid,
        tagPoses3d.isEmpty() ? kEmptyPoses3d : tagPoses3d.toArray(Pose3d[]::new),
        headingTrusted,
        yawLag);
  }

  private void pushCameraPose(Transform3d robotToCamera) {
    double[] llPose = OverVision.toLimelightRobotSpacePose(robotToCamera);
    source.setCameraPoseRobotSpace(
        llPose[0], llPose[1], llPose[2], llPose[3], llPose[4], llPose[5]);
    lastPushedTransform = robotToCamera;
  }

  private static final class HardwareLimelightSource implements OverVision.LimelightSource {
    private final String cameraName;

    HardwareLimelightSource(String cameraName) {
      this.cameraName = cameraName;
    }

    @Override
    public void setCameraPoseRobotSpace(
        double forward,
        double sideRight,
        double up,
        double rollDeg,
        double pitchDeg,
        double yawDeg) {
      LimelightHelpers.setCameraPose_RobotSpace(
          cameraName, forward, sideRight, up, rollDeg, pitchDeg, yawDeg);
    }

    @Override
    public void setImuMode(int mode) {
      LimelightHelpers.SetIMUMode(cameraName, mode);
    }

    @Override
    public void setImuAssistAlpha(double alpha) {
      LimelightHelpers.SetIMUAssistAlpha(cameraName, alpha);
    }

    @Override
    public void setThrottle(int throttle) {
      LimelightHelpers.SetThrottle(cameraName, throttle);
    }

    @Override
    public void setRobotOrientation(double yawDegrees) {
      LimelightHelpers.SetRobotOrientation(cameraName, yawDegrees, 0.0, 0.0, 0.0, 0.0, 0.0);
    }

    @Override
    public OverVision.LimelightFrame getMegaTag1() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName));
    }

    @Override
    public OverVision.LimelightFrame getMegaTag2() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName));
    }

    private static OverVision.LimelightFrame convert(LimelightHelpers.PoseEstimate est) {
      if (est == null || est.pose == null) {
        return null;
      }
      OverVision.RawTagObservation[] obs;
      if (est.rawFiducials == null || est.rawFiducials.length == 0) {
        obs = kEmptyFiducials;
      } else {
        obs = new OverVision.RawTagObservation[est.rawFiducials.length];
        for (int i = 0; i < est.rawFiducials.length; i++) {
          LimelightHelpers.RawFiducial rf = est.rawFiducials[i];
          obs[i] = new OverVision.RawTagObservation(rf.id, rf.distToCamera, rf.ambiguity);
        }
      }
      return new OverVision.LimelightFrame(
          est.pose, est.timestampSeconds, est.tagCount, est.avgTagDist, obs);
    }
  }
}
