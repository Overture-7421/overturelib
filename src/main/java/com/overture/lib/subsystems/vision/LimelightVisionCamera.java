// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;

/**
 * Limelight adapter for {@link VisionCamera} owning camera pose conversion, IMU mode, throttling,
 * MegaTag1/MegaTag2 polling, and the MegaTag1 yaw watchdog.
 */
final class LimelightVisionCamera implements VisionCamera {
  private static final int kDisabledThrottleFrames = 200;
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];
  private static final RawTagObservation[] kEmptyFiducials = new RawTagObservation[0];

  record RawTagObservation(int id, double distToCameraMeters, double ambiguity) {}

  record LimelightFrame(
      Pose2d pose,
      double timestampSeconds,
      int tagCount,
      double avgTagDistMeters,
      RawTagObservation[] fiducials) {}

  record WatchdogConfig(
      double thresholdDegrees, int minTags, int minStreak, double maxSpeedMetersPerSecond) {}

  interface Source {
    void setCameraPoseRobotSpace(
        double forward,
        double sideRight,
        double up,
        double rollDeg,
        double pitchDeg,
        double yawDeg);

    void setImuMode(int mode);

    void setImuAssistAlpha(double alpha);

    void setThrottle(int throttle);

    void setRobotOrientation(double yawDegrees);

    LimelightFrame getMegaTag1();

    LimelightFrame getMegaTag2();
  }

  private final AprilTagFieldLayout tagLayout;
  private final Source source;
  private final LimelightMode mode;
  private final double yawLatencySeconds;
  private final double imuAssistAlpha;
  private final WatchdogConfig watchdogConfig;

  private Transform3d lastPushedTransform;
  private boolean lastRobotEnabled;
  private int lastThrottle = -1;
  private double lastConsumedTimestampSeconds = Double.NaN;
  private int yawErrorStreak = 0;
  private double lastWatchdogTimestampSeconds = Double.NaN;

  static LimelightVisionCamera fromConfig(
      CameraConfig cfg,
      OverVision.Defaults defaults,
      AprilTagFieldLayout tagLayout,
      Transform3d initialRobotToCamera,
      Source source) {
    LimelightMode mode =
        cfg.getLimelightMode() != null ? cfg.getLimelightMode() : defaults.limelightMode;
    LimelightModel model =
        cfg.getLimelightModel() != null ? cfg.getLimelightModel() : defaults.limelightModel;
    double yawLatency =
        model != null ? model.getYawLatencySeconds() : LimelightModel.kDefaultYawLatencySeconds;
    double imuAlpha =
        cfg.getImuAssistAlpha() != null && Double.isFinite(cfg.getImuAssistAlpha())
            ? cfg.getImuAssistAlpha()
            : defaults.imuAssistAlpha;
    double thresholdDeg =
        cfg.getYawCorrectionThresholdDegrees() != null
                && Double.isFinite(cfg.getYawCorrectionThresholdDegrees())
            ? Math.max(0.1, cfg.getYawCorrectionThresholdDegrees())
            : defaults.yawCorrectionThresholdDegrees;
    int minTags =
        cfg.getYawCorrectionMinTags() != null
            ? Math.max(1, cfg.getYawCorrectionMinTags())
            : defaults.yawCorrectionMinTags;
    int minStreak =
        cfg.getYawCorrectionMinStreak() != null
            ? Math.max(1, cfg.getYawCorrectionMinStreak())
            : defaults.yawCorrectionMinStreak;
    double maxSpeed =
        cfg.getYawCorrectionMaxSpeedMetersPerSecond() != null
                && Double.isFinite(cfg.getYawCorrectionMaxSpeedMetersPerSecond())
            ? Math.max(0.0, cfg.getYawCorrectionMaxSpeedMetersPerSecond())
            : defaults.yawCorrectionMaxSpeedMetersPerSecond;

    return new LimelightVisionCamera(
        cfg.getName(),
        tagLayout,
        mode,
        yawLatency,
        imuAlpha,
        new WatchdogConfig(thresholdDeg, minTags, minStreak, maxSpeed),
        initialRobotToCamera,
        false,
        source);
  }

  LimelightVisionCamera(
      String cameraName,
      AprilTagFieldLayout tagLayout,
      LimelightMode mode,
      double yawLatencySeconds,
      double imuAssistAlpha,
      WatchdogConfig watchdogConfig,
      Transform3d initialRobotToCamera,
      boolean initialRobotEnabled,
      Source source) {
    this.tagLayout = Objects.requireNonNull(tagLayout, "tagLayout");
    this.source =
        source != null ? source : new HardwareLimelightSource(Objects.requireNonNull(cameraName));
    this.mode = Objects.requireNonNull(mode, "mode");
    this.yawLatencySeconds = yawLatencySeconds;
    this.imuAssistAlpha = imuAssistAlpha;
    this.watchdogConfig = Objects.requireNonNull(watchdogConfig, "watchdogConfig");
    this.lastRobotEnabled = initialRobotEnabled;

    pushCameraPose(Objects.requireNonNull(initialRobotToCamera, "initialRobotToCamera"));
    this.source.setImuMode(initialRobotEnabled ? 4 : 1);
    this.source.setImuAssistAlpha(imuAssistAlpha);
  }

  /**
   * Converts a WPILib robot-to-camera {@link Transform3d} (+X forward, +Y left, +Z up, CCW+
   * radians) into Limelight's robot-space pose convention (+X forward, +Y right, +Z up, degrees
   * with inverted roll/pitch/yaw signs matching {@link LimelightHelpers#setCameraPose_RobotSpace}).
   */
  static double[] toLimelightRobotSpacePose(Transform3d robotToCamera) {
    return new double[] {
      robotToCamera.getX(),
      -robotToCamera.getY(),
      robotToCamera.getZ(),
      -Units.radiansToDegrees(robotToCamera.getRotation().getX()),
      -Units.radiansToDegrees(robotToCamera.getRotation().getY()),
      -Units.radiansToDegrees(robotToCamera.getRotation().getZ())
    };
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
      yawErrorStreak = 0;
    }
    int wantedThrottle = ctx.throttleWhenDisabled() ? kDisabledThrottleFrames : 0;
    if (wantedThrottle != lastThrottle) {
      source.setThrottle(wantedThrottle);
      lastThrottle = wantedThrottle;
    }

    source.setRobotOrientation(ctx.estimatedPose().getRotation().getDegrees());

    if (mode == LimelightMode.MEGA_TAG_2 && ctx.robotEnabled()) {
      LimelightFrame mt1 = source.getMegaTag1();
      Optional<Rotation2d> correction = evaluateMegaTag1YawWatchdog(mt1, ctx);
      if (correction.isPresent()) {
        return new PollResult(List.of(), correction, false);
      }

      LimelightFrame mt2 = source.getMegaTag2();
      if (mt2 == null || mt2.tagCount() <= 0) {
        return PollResult.NO_TAGS;
      }
      if (mt2.timestampSeconds() <= 0.0
          || Double.compare(mt2.timestampSeconds(), lastConsumedTimestampSeconds) == 0) {
        return PollResult.EMPTY;
      }
      lastConsumedTimestampSeconds = mt2.timestampSeconds();
      return new PollResult(
          List.of(toObservation(mt2, false, yawLatencySeconds)), Optional.empty(), false);
    }

    LimelightFrame mt1 = source.getMegaTag1();
    if (mt1 == null || mt1.tagCount() <= 0) {
      return PollResult.NO_TAGS;
    }
    if (mt1.timestampSeconds() <= 0.0
        || Double.compare(mt1.timestampSeconds(), lastConsumedTimestampSeconds) == 0) {
      return PollResult.EMPTY;
    }
    lastConsumedTimestampSeconds = mt1.timestampSeconds();
    return new PollResult(
        List.of(toObservation(mt1, mt1.tagCount() >= 2, 0.0)), Optional.empty(), false);
  }

  private Optional<Rotation2d> evaluateMegaTag1YawWatchdog(LimelightFrame mt1, Context ctx) {
    ChassisSpeeds speeds = ctx.currentSpeeds();
    double speedMag = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

    boolean eligible =
        mt1 != null
            && mt1.timestampSeconds() > 0.0
            && mt1.tagCount() >= watchdogConfig.minTags()
            && speedMag < watchdogConfig.maxSpeedMetersPerSecond();

    if (!eligible) {
      yawErrorStreak = 0;
      return Optional.empty();
    }

    if (Double.compare(mt1.timestampSeconds(), lastWatchdogTimestampSeconds) == 0) {
      return Optional.empty();
    }
    lastWatchdogTimestampSeconds = mt1.timestampSeconds();

    Rotation2d chassisRotationNow = ctx.estimatedPose().getRotation();
    Rotation2d chassisRotationThen =
        ctx.historicalPoseLookup()
            .apply(mt1.timestampSeconds())
            .map(Pose2d::getRotation)
            .orElse(chassisRotationNow);
    Rotation2d rotationSinceSample = chassisRotationNow.minus(chassisRotationThen);

    double yawErrorDeg =
        Math.abs(mt1.pose().getRotation().getDegrees() - chassisRotationThen.getDegrees()) % 360.0;
    if (yawErrorDeg > 180.0) {
      yawErrorDeg = 360.0 - yawErrorDeg;
    }

    if (yawErrorDeg > watchdogConfig.thresholdDegrees()) {
      if (++yawErrorStreak >= watchdogConfig.minStreak()) {
        yawErrorStreak = 0;
        return Optional.of(mt1.pose().getRotation().plus(rotationSinceSample));
      }
    } else {
      yawErrorStreak = 0;
    }
    return Optional.empty();
  }

  private Observation toObservation(LimelightFrame frame, boolean headingTrusted, double yawLag) {
    RawTagObservation[] fids = frame.fiducials();
    double sumX = 0.0;
    double sumY = 0.0;
    int knownTags = 0;
    double ambiguitySum = 0.0;
    int ambiguityCount = 0;

    List<Pose3d> tagPoses3d =
        (fids != null && fids.length > 0) ? new ArrayList<>(fids.length) : List.of();
    if (fids != null) {
      for (RawTagObservation fid : fids) {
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
    double[] llPose = toLimelightRobotSpacePose(robotToCamera);
    source.setCameraPoseRobotSpace(
        llPose[0], llPose[1], llPose[2], llPose[3], llPose[4], llPose[5]);
    lastPushedTransform = robotToCamera;
  }

  private static final class HardwareLimelightSource implements Source {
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
    public LimelightFrame getMegaTag1() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName));
    }

    @Override
    public LimelightFrame getMegaTag2() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName));
    }

    private static LimelightFrame convert(LimelightHelpers.PoseEstimate est) {
      if (est == null || est.pose == null) {
        return null;
      }
      RawTagObservation[] obs;
      if (est.rawFiducials == null || est.rawFiducials.length == 0) {
        obs = kEmptyFiducials;
      } else {
        obs = new RawTagObservation[est.rawFiducials.length];
        for (int i = 0; i < est.rawFiducials.length; i++) {
          LimelightHelpers.RawFiducial rf = est.rawFiducials[i];
          obs[i] = new RawTagObservation(rf.id, rf.distToCamera, rf.ambiguity);
        }
      }
      return new LimelightFrame(est.pose, est.timestampSeconds, est.tagCount, est.avgTagDist, obs);
    }
  }
}
