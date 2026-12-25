// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;

/**
 * Limelight adapter for {@link VisionCamera} owning camera pose conversion, IMU mode, throttling,
 * MegaTag1/MegaTag2 polling, and the MegaTag1 yaw watchdog.
 */
final class LimelightVisionCamera implements VisionCamera {
  private static final int kDisabledThrottleFrames = 200;
  private static final int kDisabledOrientationIntervalTicks = 5;
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];
  private static final RawTagObservation[] kEmptyFiducials = new RawTagObservation[0];

  /** Raw fiducial detection extracted from a Limelight frame. */
  record RawTagObservation(int id, double distToCameraMeters, double ambiguity) {}

  /** Parsed MegaTag1 or MegaTag2 pose estimate with per-tag observations. */
  record LimelightFrame(
      Pose2d pose,
      double timestampSeconds,
      int tagCount,
      double avgTagDistMeters,
      RawTagObservation[] fiducials) {}

  /** Thresholds governing the MegaTag1 yaw-disagreement watchdog. */
  record WatchdogConfig(
      double thresholdDegrees, int minTags, int minStreak, double maxSpeedMetersPerSecond) {}

  /** Hardware/test seam for reading and configuring one Limelight camera. */
  interface Source {
    /** Pushes the 6-DOF camera mount pose in Limelight robot space (meters, degrees). */
    void setCameraPoseRobotSpace(
        double forward,
        double sideRight,
        double up,
        double rollDeg,
        double pitchDeg,
        double yawDeg);

    /** Sets the Limelight 4 onboard IMU mode (e.g. 1 while disabled, 4 while enabled). */
    void setImuMode(int mode);

    /** Sets the Limelight 4 IMU-assist complementary filter alpha gain. */
    void setImuAssistAlpha(double alpha);

    /** Sets thermal frame throttling (frames skipped between captures). */
    void setThrottle(int throttle);

    /** Sets the active Limelight pipeline index. */
    default void setPipelineIndex(int pipelineIndex) {}

    /** Sends the robot's current field yaw (degrees) for MegaTag2 solves. */
    void setRobotOrientation(double yawDegrees);

    /** Reads the latest MegaTag1 pose estimate frame, or null when unavailable. */
    LimelightFrame getMegaTag1();

    /** Reads the latest MegaTag2 pose estimate frame, or null when unavailable. */
    LimelightFrame getMegaTag2();
  }

  private final Field tagLayout;
  private final Source source;
  private final LimelightMode mode;
  private final double yawLatencySeconds;
  private final double imuAssistAlpha;
  private final WatchdogConfig watchdogConfig;
  private final AlliancePipelineSelector pipelineSelector;

  private Transform3d lastPushedTransform;
  private boolean lastRobotEnabled;
  private int lastThrottle = -1;
  private double lastConsumedTimestampSeconds = Double.NaN;
  private int yawErrorStreak = 0;
  private double lastWatchdogTimestampSeconds = Double.NaN;
  private int disabledOrientationTick = 0;

  /** Creates a Limelight camera adapter from per-camera config and shared vision defaults. */
  static LimelightVisionCamera fromConfig(
      CameraConfig.Limelight cfg,
      OverVision.Defaults defaults,
      Field tagLayout,
      Transform3d initialRobotToCamera,
      Source source) {
    LimelightMode mode = cfg.getMode() != null ? cfg.getMode() : defaults.limelightMode;
    LimelightModel model = cfg.getModel() != null ? cfg.getModel() : defaults.limelightModel;
    double yawLatency =
        model != null ? model.getYawLatencySeconds() : LimelightModel.kDefaultYawLatencySeconds;
    double imuAlpha =
        cfg.getImuAssistAlpha() != null && Double.isFinite(cfg.getImuAssistAlpha())
            ? cfg.getImuAssistAlpha()
            : defaults.imuAssistAlpha;
    return new LimelightVisionCamera(
        cfg.getName(),
        tagLayout,
        mode,
        yawLatency,
        imuAlpha,
        resolveWatchdogConfig(cfg, defaults),
        new AlliancePipelineSelector(cfg.getBlueAlliancePipeline(), cfg.getRedAlliancePipeline()),
        initialRobotToCamera,
        false,
        source);
  }

  /** Merges per-camera MegaTag1 yaw-watchdog overrides with shared {@link OverVision.Defaults}. */
  private static WatchdogConfig resolveWatchdogConfig(
      CameraConfig.Limelight cfg, OverVision.Defaults defaults) {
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
    return new WatchdogConfig(thresholdDeg, minTags, minStreak, maxSpeed);
  }

  /**
   * Constructs a Limelight vision camera adapter without alliance pipeline switching (for tests).
   */
  LimelightVisionCamera(
      String cameraName,
      Field tagLayout,
      LimelightMode mode,
      double yawLatencySeconds,
      double imuAssistAlpha,
      WatchdogConfig watchdogConfig,
      Transform3d initialRobotToCamera,
      boolean initialRobotEnabled,
      Source source) {
    this(
        cameraName,
        tagLayout,
        mode,
        yawLatencySeconds,
        imuAssistAlpha,
        watchdogConfig,
        new AlliancePipelineSelector(null, null),
        initialRobotToCamera,
        initialRobotEnabled,
        source);
  }

  /**
   * Constructs a Limelight vision camera adapter and pushes its initial mount pose and IMU mode.
   */
  LimelightVisionCamera(
      String cameraName,
      Field tagLayout,
      LimelightMode mode,
      double yawLatencySeconds,
      double imuAssistAlpha,
      WatchdogConfig watchdogConfig,
      AlliancePipelineSelector pipelineSelector,
      Transform3d initialRobotToCamera,
      boolean initialRobotEnabled,
      Source source) {
    this.tagLayout = Objects.requireNonNull(tagLayout, "tagLayout");
    this.source =
        source != null
            ? source
            : new HardwareLimelightSource(Objects.requireNonNull(cameraName), tagLayout);
    this.mode = Objects.requireNonNull(mode, "mode");
    this.yawLatencySeconds = yawLatencySeconds;
    this.imuAssistAlpha = imuAssistAlpha;
    this.watchdogConfig = Objects.requireNonNull(watchdogConfig, "watchdogConfig");
    this.pipelineSelector = Objects.requireNonNull(pipelineSelector, "pipelineSelector");
    this.lastRobotEnabled = initialRobotEnabled;

    pushCameraPose(Objects.requireNonNull(initialRobotToCamera, "initialRobotToCamera"));
    this.source.setImuMode(initialRobotEnabled ? 4 : 1);
    this.source.setImuAssistAlpha(imuAssistAlpha);
  }

  /**
   * Converts a WPILib 3D robot-to-camera transform into Limelight's 6-element robot-space pose
   * array {@code [forward, right, up, rollDeg, pitchDeg, yawDeg]}.
   */
  static double[] toLimelightRobotSpacePose(Transform3d robotToCamera) {
    return new double[] {
      robotToCamera.getX(),
      -robotToCamera.getY(),
      robotToCamera.getZ(),
      -UnitConversions.radiansToDegrees(robotToCamera.getRotation().getX()),
      -UnitConversions.radiansToDegrees(robotToCamera.getRotation().getY()),
      -UnitConversions.radiansToDegrees(robotToCamera.getRotation().getZ())
    };
  }

  @Override
  public PollResult poll(Context ctx) {
    syncHardwareSettings(ctx);
    if (!ctx.throttleWhenDisabled()) {
      disabledOrientationTick = 0;
      source.setRobotOrientation(ctx.estimatedPose().getRotation().getDegrees());
    } else if ((disabledOrientationTick++ % kDisabledOrientationIntervalTicks) == 0) {
      source.setRobotOrientation(ctx.estimatedPose().getRotation().getDegrees());
    }

    if (mode == LimelightMode.MEGA_TAG_2 && ctx.robotEnabled()) {
      double speedMag = VisionSpeedMath.planarSpeedMetersPerSecond(ctx.currentSpeeds());
      if (speedMag < watchdogConfig.maxSpeedMetersPerSecond()) {
        Optional<Rotation2d> correction = evaluateMegaTag1YawWatchdog(source.getMegaTag1(), ctx);
        if (correction.isPresent()) {
          return new PollResult(List.of(), correction, false);
        }
      } else {
        yawErrorStreak = 0;
      }
      return consumeFrame(source.getMegaTag2(), false, yawLatencySeconds);
    }

    LimelightFrame mt1 = source.getMegaTag1();
    boolean trustedHeading = mt1 != null && mt1.tagCount() >= 2;
    return consumeFrame(mt1, trustedHeading, 0.0);
  }

  /** Pushes updated camera mount pose, IMU mode, and disabled throttling only on change. */
  private void syncHardwareSettings(Context ctx) {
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
    pipelineSelector.nextPipelineToApply(ctx.redAlliance()).ifPresent(source::setPipelineIndex);
  }

  /**
   * Deduplicates {@code frame} by timestamp and wraps valid observations into a {@link PollResult}.
   */
  private PollResult consumeFrame(
      LimelightFrame frame, boolean headingTrusted, double frameYawLatencySec) {
    if (frame == null || frame.tagCount() <= 0) {
      return PollResult.NO_TAGS;
    }
    if (frame.timestampSeconds() <= 0.0
        || Double.compare(frame.timestampSeconds(), lastConsumedTimestampSeconds) == 0) {
      return PollResult.EMPTY;
    }
    lastConsumedTimestampSeconds = frame.timestampSeconds();
    return new PollResult(
        List.of(toObservation(frame, headingTrusted, frameYawLatencySec)), Optional.empty(), false);
  }

  /**
   * Evaluates the MegaTag1 yaw watchdog and returns a corrected current heading on sustained drift.
   */
  private Optional<Rotation2d> evaluateMegaTag1YawWatchdog(LimelightFrame mt1, Context ctx) {
    double speedMag = VisionSpeedMath.planarSpeedMetersPerSecond(ctx.currentSpeeds());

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

  /**
   * Converts a raw Limelight pose frame and fiducial array into a normalized {@link Observation}.
   */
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

  /**
   * Pushes {@code robotToCamera} to Limelight robot space and caches it to avoid redundant writes.
   */
  private void pushCameraPose(Transform3d robotToCamera) {
    double[] llPose = toLimelightRobotSpacePose(robotToCamera);
    source.setCameraPoseRobotSpace(
        llPose[0], llPose[1], llPose[2], llPose[3], llPose[4], llPose[5]);
    lastPushedTransform = robotToCamera;
  }

  /** Converts a Limelight wpiBlue estimate to WPILib field-center coordinates. */
  static Pose2d fromBlueCorner(Pose2d pose, Field field) {
    // Limelight wpiBlue is always measured from the blue wall's right corner.
    return new Pose2d(
        pose.getX() - field.getFieldLength() / 2.0,
        pose.getY() - field.getFieldWidth() / 2.0,
        pose.getRotation());
  }

  /** Production {@link Source} backed by {@link LimelightHelpers} over NetworkTables. */
  private static final class HardwareLimelightSource implements Source {
    private final String cameraName;

    private final Field field;

    /** Constructs a NetworkTables source for the specified camera and field. */
    HardwareLimelightSource(String cameraName, Field field) {
      this.field = field;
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
    public void setPipelineIndex(int pipelineIndex) {
      LimelightHelpers.setPipelineIndex(cameraName, pipelineIndex);
    }

    @Override
    public void setRobotOrientation(double yawDegrees) {
      LimelightHelpers.SetRobotOrientation_NoFlush(cameraName, yawDegrees, 0.0, 0.0, 0.0, 0.0, 0.0);
    }

    @Override
    public LimelightFrame getMegaTag1() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName));
    }

    @Override
    public LimelightFrame getMegaTag2() {
      return convert(LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName));
    }

    /** Converts a {@link LimelightHelpers.PoseEstimate} into an internal {@link LimelightFrame}. */
    private LimelightFrame convert(LimelightHelpers.PoseEstimate est) {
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
      return new LimelightFrame(
          fromBlueCorner(est.pose, field), est.timestampSeconds, est.tagCount, est.avgTagDist, obs);
    }
  }
}
