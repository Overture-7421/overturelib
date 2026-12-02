// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableRegistry;
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Unified AprilTag vision subsystem managing an arbitrary list of Limelight and PhotonVision
 * cameras and feeding structured {@link VisionMeasurement}s to {@link SwerveChassis}.
 *
 * <p>Publishes live per-camera tuning knobs ({@code TrustScale}, {@code Enabled}) and read-only
 * learned mounting offsets ({@code LearnedOffset/X}, {@code Y}, {@code Yaw}) under {@code
 * /Tunables/Vision/<cameraName>}, while keeping {@code /Vision/<cameraName>/Pose}, {@code
 * /Vision/<cameraName>/TargetPoses}, and {@code /Vision/ThrottleWhenDisabled} compatible with
 * existing dashboard layouts.
 */
public class OverVision extends SubsystemBase implements ComplexTunable, AutoCloseable {
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];
  private static final double kPhotonTrigSolveYawLatencySeconds = 0.005;
  private static final int kDisabledThrottleFrames = 200;

  /**
   * Shared default tuning applied to any {@link CameraConfig} that leaves an optional setting
   * unset.
   */
  public static class Defaults {
    /** Default Limelight botpose mode while enabled. */
    public LimelightMode limelightMode = LimelightMode.MEGA_TAG_2;

    /**
     * Default Limelight hardware model ({@code null} uses the conservative {@link
     * LimelightModel#kDefaultYawLatencySeconds} = 15 ms).
     */
    public LimelightModel limelightModel = null;

    /** Default Limelight Mode 4 complementary IMU assist alpha. */
    public double imuAssistAlpha = 0.005;

    /** Default MegaTag1 yaw watchdog disagreement threshold, in degrees. */
    public double yawCorrectionThresholdDegrees = 5.0;

    /** Default minimum visible AprilTag count for the MegaTag1 yaw watchdog. */
    public int yawCorrectionMinTags = 2;

    /** Default consecutive disagreeing frames required before the MegaTag1 yaw watchdog snaps. */
    public int yawCorrectionMinStreak = 5;

    /**
     * Default maximum chassis translation speed under which the MegaTag1 yaw watchdog may act, in
     * meters per second.
     */
    public double yawCorrectionMaxSpeedMetersPerSecond = 0.5;

    /** Default PhotonVision single-tag fallback strategy. */
    public SingleTagStrategy singleTagStrategy = SingleTagStrategy.LOWEST_AMBIGUITY;

    /** Default per-camera trust multiplier ({@code 1.0} = nominal). */
    public double trustScale = 1.0;

    /** Constructs default vision settings. */
    public Defaults() {}

    /**
     * Copies another {@link Defaults} instance by value.
     *
     * @param other defaults to copy
     */
    public Defaults(Defaults other) {
      Objects.requireNonNull(other, "other");
      this.limelightMode =
          Objects.requireNonNullElse(other.limelightMode, LimelightMode.MEGA_TAG_2);
      this.limelightModel = other.limelightModel;
      this.imuAssistAlpha = Double.isFinite(other.imuAssistAlpha) ? other.imuAssistAlpha : 0.005;
      this.yawCorrectionThresholdDegrees =
          Double.isFinite(other.yawCorrectionThresholdDegrees)
              ? Math.max(0.1, other.yawCorrectionThresholdDegrees)
              : 5.0;
      this.yawCorrectionMinTags = Math.max(1, other.yawCorrectionMinTags);
      this.yawCorrectionMinStreak = Math.max(1, other.yawCorrectionMinStreak);
      this.yawCorrectionMaxSpeedMetersPerSecond =
          Double.isFinite(other.yawCorrectionMaxSpeedMetersPerSecond)
              ? Math.max(0.0, other.yawCorrectionMaxSpeedMetersPerSecond)
              : 0.5;
      this.singleTagStrategy =
          Objects.requireNonNullElse(other.singleTagStrategy, SingleTagStrategy.LOWEST_AMBIGUITY);
      this.trustScale = clampTrustScale(other.trustScale);
    }
  }

  /* -------------------- Package-private seams for hardware-free unit tests -------------------- */

  interface ChassisBridge {
    Pose2d getEstimatedPose();

    Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds);

    ChassisSpeeds getCurrentSpeeds();

    void resetHeading(double angleDegrees);

    boolean addVisionMeasurement(VisionMeasurement measurement);

    SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId);
  }

  interface VisionTelemetry {
    void logPose(String path, Pose2d pose, double latencySeconds);

    void logTargetPoses(String path, Pose3d[] poses);
  }

  record RawTagObservation(int id, double distToCameraMeters, double ambiguity) {}

  record LimelightFrame(
      Pose2d pose,
      double timestampSeconds,
      int tagCount,
      double avgTagDistMeters,
      RawTagObservation[] fiducials) {}

  interface LimelightSource {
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

  record PhotonSolvedFrame(
      Pose3d estimatedPose,
      double timestampSeconds,
      boolean isMultiTagCoproc,
      boolean isTrigSolve,
      List<PhotonTargetObservation> allTargets) {}

  record PhotonTargetObservation(
      int fiducialId, Transform3d bestCameraToTarget, double poseAmbiguity) {}

  interface PhotonSource {
    void setRobotToCameraTransform(Transform3d robotToCamera);

    void addHeadingData(double timestampSeconds, Rotation2d heading);

    void resetHeadingData(double timestampSeconds, Rotation2d heading);

    List<PhotonSolvedFrame> pollUnreadFrames(SingleTagStrategy singleTagStrategy);
  }

  interface CameraSourceFactory {
    LimelightSource createLimelight(String cameraName);

    PhotonSource createPhoton(
        String cameraName, AprilTagFieldLayout tagLayout, Transform3d initialRobotToCamera);
  }

  // Dashboard switch: turn off to tune Limelight exposure/brightness at full rate while disabled.
  private static final BooleanEntry throttleWhenDisabledEntry =
      NetworkTableInstance.getDefault()
          .getBooleanTopic("/Vision/ThrottleWhenDisabled")
          .getEntry(true);

  static {
    throttleWhenDisabledEntry.set(true);
  }

  private static final VisionTelemetry kDefaultTelemetry =
      new VisionTelemetry() {
        @Override
        public void logPose(String path, Pose2d pose, double latencySeconds) {
          Logging.logPose(path, pose, latencySeconds, Logging.Destination.BOTH);
        }

        @Override
        public void logTargetPoses(String path, Pose3d[] poses) {
          Logging.logPoses(path, poses, Logging.Destination.BOTH);
        }
      };

  private static final CameraSourceFactory kDefaultSourceFactory =
      new CameraSourceFactory() {
        @Override
        public LimelightSource createLimelight(String cameraName) {
          return new HardwareLimelightSource(cameraName);
        }

        @Override
        public PhotonSource createPhoton(
            String cameraName, AprilTagFieldLayout tagLayout, Transform3d initialRobotToCamera) {
          return new HardwarePhotonSource(cameraName, tagLayout, initialRobotToCamera);
        }
      };

  private record PendingMeasurement(VisionMeasurement measurement, String poseLogPath) {}

  private final class CameraSlot {
    final int cameraId;
    final String name;
    final CameraKind kind;
    final Supplier<Transform3d> robotToCameraSupplier;
    final LimelightMode limelightMode;
    final double limelightYawLatencySeconds;
    final double imuAssistAlpha;
    final double yawCorrectionThresholdDegrees;
    final int yawCorrectionMinTags;
    final int yawCorrectionMinStreak;
    final double yawCorrectionMaxSpeed;
    final SingleTagStrategy singleTagStrategy;
    final String poseLogPath;
    final String targetPosesLogPath;

    double trustScale;
    boolean enabled;

    LimelightSource limelight;
    PhotonSource photon;
    Transform3d lastPushedTransform;
    boolean lastRobotEnabled;
    int lastThrottle = -1;
    int yawErrorStreak;
    double lastWatchdogTimestampSeconds = Double.NaN;
    double lastConsumedTimestampSeconds = Double.NaN;

    CameraSlot(int cameraId, CameraConfig cfg, Defaults defaults) {
      this.cameraId = cameraId;
      this.name = cfg.getName();
      this.kind = cfg.getKind();
      this.robotToCameraSupplier = cfg.getRobotToCameraSupplier();
      this.limelightMode =
          cfg.getLimelightMode() != null ? cfg.getLimelightMode() : defaults.limelightMode;
      LimelightModel model =
          cfg.getLimelightModel() != null ? cfg.getLimelightModel() : defaults.limelightModel;
      this.limelightYawLatencySeconds =
          model != null ? model.getYawLatencySeconds() : LimelightModel.kDefaultYawLatencySeconds;
      this.imuAssistAlpha =
          cfg.getImuAssistAlpha() != null && Double.isFinite(cfg.getImuAssistAlpha())
              ? cfg.getImuAssistAlpha()
              : defaults.imuAssistAlpha;
      this.yawCorrectionThresholdDegrees =
          cfg.getYawCorrectionThresholdDegrees() != null
                  && Double.isFinite(cfg.getYawCorrectionThresholdDegrees())
              ? Math.max(0.1, cfg.getYawCorrectionThresholdDegrees())
              : defaults.yawCorrectionThresholdDegrees;
      this.yawCorrectionMinTags =
          cfg.getYawCorrectionMinTags() != null
              ? Math.max(1, cfg.getYawCorrectionMinTags())
              : defaults.yawCorrectionMinTags;
      this.yawCorrectionMinStreak =
          cfg.getYawCorrectionMinStreak() != null
              ? Math.max(1, cfg.getYawCorrectionMinStreak())
              : defaults.yawCorrectionMinStreak;
      this.yawCorrectionMaxSpeed =
          cfg.getYawCorrectionMaxSpeedMetersPerSecond() != null
                  && Double.isFinite(cfg.getYawCorrectionMaxSpeedMetersPerSecond())
              ? Math.max(0.0, cfg.getYawCorrectionMaxSpeedMetersPerSecond())
              : defaults.yawCorrectionMaxSpeedMetersPerSecond;
      this.singleTagStrategy =
          cfg.getSingleTagStrategy() != null
              ? cfg.getSingleTagStrategy()
              : defaults.singleTagStrategy;
      this.trustScale =
          cfg.getTrustScale() != null
              ? clampTrustScale(cfg.getTrustScale())
              : clampTrustScale(defaults.trustScale);
      this.enabled = cfg.isEnabled();
      this.poseLogPath = "/Vision/" + name + "/Pose";
      this.targetPosesLogPath = "/Vision/" + name + "/TargetPoses";
    }
  }

  private final AprilTagFieldLayout tagLayout;
  private final ChassisBridge chassis;
  private final VisionTelemetry telemetry;
  private final BooleanSupplier robotEnabledSupplier;
  private final BooleanSupplier throttleWhenDisabledSupplier;
  private final DoubleSupplier clockSecondsSupplier;
  private final List<CameraSlot> cameraSlots = new ArrayList<>();
  private final Map<String, CameraSlot> slotsByName = new LinkedHashMap<>();
  private final List<PendingMeasurement> pendingMeasurements = new ArrayList<>();

  private boolean systemEnabled = true;

  /**
   * Constructs an {@link OverVision} subsystem with default shared settings.
   *
   * @param tagLayout field AprilTag layout
   * @param chassis swerve chassis receiving fused vision measurements
   * @param cameras cameras to initialize
   */
  public OverVision(
      AprilTagFieldLayout tagLayout, SwerveChassis chassis, List<CameraConfig> cameras) {
    this(tagLayout, chassis, new Defaults(), cameras);
  }

  /**
   * Constructs an {@link OverVision} subsystem with custom shared default settings.
   *
   * @param tagLayout field AprilTag layout
   * @param chassis swerve chassis receiving fused vision measurements
   * @param defaults shared defaults inherited by cameras that omit optional overrides
   * @param cameras cameras to initialize
   */
  public OverVision(
      AprilTagFieldLayout tagLayout,
      SwerveChassis chassis,
      Defaults defaults,
      List<CameraConfig> cameras) {
    this(
        tagLayout,
        wrapChassis(Objects.requireNonNull(chassis, "chassis")),
        defaults,
        cameras,
        kDefaultSourceFactory,
        kDefaultTelemetry,
        RobotState::isEnabled,
        throttleWhenDisabledEntry::get,
        Timer::getFPGATimestamp);
  }

  OverVision(
      AprilTagFieldLayout tagLayout,
      ChassisBridge chassis,
      Defaults defaults,
      List<CameraConfig> cameras,
      CameraSourceFactory sourceFactory,
      VisionTelemetry telemetry,
      BooleanSupplier robotEnabledSupplier,
      BooleanSupplier throttleWhenDisabledSupplier,
      DoubleSupplier clockSecondsSupplier) {
    this.tagLayout = Objects.requireNonNull(tagLayout, "tagLayout");
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    Defaults safeDefaults = new Defaults(Objects.requireNonNull(defaults, "defaults"));
    Objects.requireNonNull(cameras, "cameras");
    Objects.requireNonNull(sourceFactory, "sourceFactory");
    this.telemetry = Objects.requireNonNull(telemetry, "telemetry");
    this.robotEnabledSupplier =
        Objects.requireNonNull(robotEnabledSupplier, "robotEnabledSupplier");
    this.throttleWhenDisabledSupplier =
        Objects.requireNonNull(throttleWhenDisabledSupplier, "throttleWhenDisabledSupplier");
    this.clockSecondsSupplier =
        Objects.requireNonNull(clockSecondsSupplier, "clockSecondsSupplier");

    Set<String> seenNames = new HashSet<>();
    for (int i = 0; i < cameras.size(); i++) {
      CameraConfig rawCfg = Objects.requireNonNull(cameras.get(i), "cameras[" + i + "]");
      CameraConfig cfg = new CameraConfig(rawCfg);
      if (!seenNames.add(cfg.getName())) {
        throw new IllegalArgumentException("Duplicate camera name in OverVision: " + cfg.getName());
      }

      CameraSlot slot = new CameraSlot(i, cfg, safeDefaults);
      Transform3d initialTransform =
          Objects.requireNonNull(
              slot.robotToCameraSupplier.get(),
              "robotToCameraSupplier returned null for camera " + slot.name);

      if (slot.kind == CameraKind.LIMELIGHT) {
        slot.limelight = sourceFactory.createLimelight(slot.name);
        pushLimelightCameraPose(slot, initialTransform);
        slot.limelight.setImuMode(1);
        slot.limelight.setImuAssistAlpha(slot.imuAssistAlpha);
      } else {
        slot.photon = sourceFactory.createPhoton(slot.name, this.tagLayout, initialTransform);
      }

      cameraSlots.add(slot);
      slotsByName.put(slot.name, slot);
    }

    TunableRegistry.remove("/Vision");
    Tunables.publish("/Vision", this);
  }

  private static ChassisBridge wrapChassis(SwerveChassis swerveChassis) {
    return new ChassisBridge() {
      @Override
      public Pose2d getEstimatedPose() {
        return swerveChassis.getEstimatedPose();
      }

      @Override
      public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
        return swerveChassis.getEstimatedPoseAt(timestampSeconds);
      }

      @Override
      public ChassisSpeeds getCurrentSpeeds() {
        return swerveChassis.getCurrentSpeeds();
      }

      @Override
      public void resetHeading(double angleDegrees) {
        swerveChassis.resetHeading(angleDegrees);
      }

      @Override
      public boolean addVisionMeasurement(VisionMeasurement measurement) {
        return swerveChassis.addVisionMeasurement(measurement);
      }

      @Override
      public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
        return swerveChassis.getLearnedCameraOffset(cameraId);
      }
    };
  }

  private static double clampTrustScale(double trustScale) {
    return Double.isFinite(trustScale) ? MathUtil.clamp(trustScale, 0.1, 10.0) : 1.0;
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

  private static Transform2d toPlanarTransform(Transform3d transform3d) {
    return new Transform2d(
        transform3d.getX(), transform3d.getY(), transform3d.getRotation().toRotation2d());
  }

  private static void pushLimelightCameraPose(CameraSlot slot, Transform3d transform) {
    double[] llPose = toLimelightRobotSpacePose(transform);
    slot.limelight.setCameraPoseRobotSpace(
        llPose[0], llPose[1], llPose[2], llPose[3], llPose[4], llPose[5]);
    slot.lastPushedTransform = transform;
  }

  /**
   * Enables or disables all cameras in this vision system.
   *
   * @param enabled whether vision processing is active
   */
  public void setEnabled(boolean enabled) {
    this.systemEnabled = enabled;
  }

  /**
   * Returns whether the vision system as a whole is enabled.
   *
   * @return {@code true} if enabled
   */
  public boolean isEnabled() {
    return systemEnabled;
  }

  /**
   * Enables or disables one camera by name.
   *
   * @param cameraName coprocessor name of the camera
   * @param enabled whether that camera contributes measurements
   * @throws IllegalArgumentException if {@code cameraName} is unknown
   */
  public void setCameraEnabled(String cameraName, boolean enabled) {
    CameraSlot slot = requireCamera(cameraName);
    if (slot.enabled != enabled) {
      slot.enabled = enabled;
      setChildTunableChanged(slot.name + "/Enabled");
    }
  }

  /**
   * Returns whether the named camera is currently enabled.
   *
   * @param cameraName coprocessor name of the camera
   * @return {@code true} if that camera is enabled (independent of {@link #isEnabled()})
   * @throws IllegalArgumentException if {@code cameraName} is unknown
   */
  public boolean isCameraEnabled(String cameraName) {
    return requireCamera(cameraName).enabled;
  }

  /**
   * Updates the trust multiplier for one camera at runtime.
   *
   * @param cameraName coprocessor name of the camera
   * @param trustScale positive trust multiplier (clamped to {@code [0.1, 10.0]})
   * @throws IllegalArgumentException if {@code cameraName} is unknown
   */
  public void setCameraTrustScale(String cameraName, double trustScale) {
    CameraSlot slot = requireCamera(cameraName);
    if (!Double.isFinite(trustScale)) {
      return;
    }
    double clamped = clampTrustScale(trustScale);
    if (Double.compare(slot.trustScale, clamped) != 0) {
      slot.trustScale = clamped;
      setChildTunableChanged(slot.name + "/TrustScale");
    }
  }

  /**
   * Returns the current trust multiplier for the named camera.
   *
   * @param cameraName coprocessor name of the camera
   * @return active trust multiplier
   * @throws IllegalArgumentException if {@code cameraName} is unknown
   */
  public double getCameraTrustScale(String cameraName) {
    return requireCamera(cameraName).trustScale;
  }

  /**
   * Returns the number of cameras managed by this vision system.
   *
   * @return camera count
   */
  public int getCameraCount() {
    return cameraSlots.size();
  }

  private CameraSlot requireCamera(String cameraName) {
    Objects.requireNonNull(cameraName, "cameraName");
    CameraSlot slot = slotsByName.get(cameraName);
    if (slot == null) {
      throw new IllegalArgumentException("Unknown camera name: " + cameraName);
    }
    return slot;
  }

  @Override
  public void periodic() {
    if (!systemEnabled) {
      return;
    }

    double now = clockSecondsSupplier.getAsDouble();
    boolean robotEnabled = robotEnabledSupplier.getAsBoolean();
    boolean throttleDisabled = !robotEnabled && throttleWhenDisabledSupplier.getAsBoolean();

    pendingMeasurements.clear();

    for (int i = 0; i < cameraSlots.size(); i++) {
      CameraSlot slot = cameraSlots.get(i);
      if (!slot.enabled) {
        continue;
      }
      if (slot.kind == CameraKind.LIMELIGHT) {
        pollLimelightCamera(slot, now, robotEnabled, throttleDisabled);
      } else {
        pollPhotonCamera(slot, now);
      }
    }

    if (pendingMeasurements.size() > 1) {
      pendingMeasurements.sort(Comparator.comparingDouble(p -> p.measurement().timestampSeconds()));
    }

    for (int i = 0; i < pendingMeasurements.size(); i++) {
      PendingMeasurement pending = pendingMeasurements.get(i);
      VisionMeasurement meas = pending.measurement();
      chassis.addVisionMeasurement(meas);
      double latency = Math.max(0.0, now - meas.timestampSeconds());
      telemetry.logPose(pending.poseLogPath(), meas.pose(), latency);
    }
  }

  private void pollLimelightCamera(
      CameraSlot slot, double now, boolean robotEnabled, boolean throttleDisabled) {
    Transform3d robotToCamera =
        Objects.requireNonNull(
            slot.robotToCameraSupplier.get(),
            "robotToCameraSupplier returned null for camera " + slot.name);
    if (!robotToCamera.equals(slot.lastPushedTransform)) {
      pushLimelightCameraPose(slot, robotToCamera);
    }

    if (robotEnabled != slot.lastRobotEnabled) {
      slot.limelight.setImuMode(robotEnabled ? 4 : 1);
      slot.limelight.setImuAssistAlpha(slot.imuAssistAlpha);
      slot.lastRobotEnabled = robotEnabled;
      slot.yawErrorStreak = 0;
    }

    int wantedThrottle = throttleDisabled ? kDisabledThrottleFrames : 0;
    if (wantedThrottle != slot.lastThrottle) {
      slot.limelight.setThrottle(wantedThrottle);
      slot.lastThrottle = wantedThrottle;
    }

    double robotYawDeg = chassis.getEstimatedPose().getRotation().getDegrees();
    slot.limelight.setRobotOrientation(robotYawDeg);

    if (slot.limelightMode == LimelightMode.MEGA_TAG_2 && robotEnabled) {
      LimelightFrame mt1 = slot.limelight.getMegaTag1();
      if (runMegaTag1YawWatchdog(slot, mt1, now)) {
        return;
      }

      LimelightFrame mt2 = slot.limelight.getMegaTag2();
      if (mt2 == null || mt2.tagCount() <= 0) {
        telemetry.logTargetPoses(slot.targetPosesLogPath, kEmptyPoses3d);
        return;
      }
      if (mt2.timestampSeconds() <= 0.0
          || Double.compare(mt2.timestampSeconds(), slot.lastConsumedTimestampSeconds) == 0) {
        return;
      }
      slot.lastConsumedTimestampSeconds = mt2.timestampSeconds();
      enqueueLimelightFrame(slot, mt2, robotToCamera, false, slot.limelightYawLatencySeconds);
    } else {
      LimelightFrame mt1 = slot.limelight.getMegaTag1();
      if (mt1 == null || mt1.tagCount() <= 0) {
        telemetry.logTargetPoses(slot.targetPosesLogPath, kEmptyPoses3d);
        return;
      }
      if (mt1.timestampSeconds() <= 0.0
          || Double.compare(mt1.timestampSeconds(), slot.lastConsumedTimestampSeconds) == 0) {
        return;
      }
      slot.lastConsumedTimestampSeconds = mt1.timestampSeconds();
      boolean trustHeading = mt1.tagCount() >= 2;
      enqueueLimelightFrame(slot, mt1, robotToCamera, trustHeading, 0.0);
    }
  }

  private boolean runMegaTag1YawWatchdog(CameraSlot slot, LimelightFrame mt1, double now) {
    ChassisSpeeds speeds = chassis.getCurrentSpeeds();
    double speedMag = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

    boolean eligible =
        mt1 != null
            && mt1.timestampSeconds() > 0.0
            && mt1.tagCount() >= slot.yawCorrectionMinTags
            && speedMag < slot.yawCorrectionMaxSpeed;

    if (!eligible) {
      slot.yawErrorStreak = 0;
      return false;
    }

    if (Double.compare(mt1.timestampSeconds(), slot.lastWatchdogTimestampSeconds) == 0) {
      return false;
    }
    slot.lastWatchdogTimestampSeconds = mt1.timestampSeconds();

    Rotation2d chassisRotationNow = chassis.getEstimatedPose().getRotation();
    Rotation2d chassisRotationThen =
        chassis
            .getEstimatedPoseAt(mt1.timestampSeconds())
            .map(Pose2d::getRotation)
            .orElse(chassisRotationNow);
    Rotation2d rotationSinceSample = chassisRotationNow.minus(chassisRotationThen);

    double yawErrorDeg =
        Math.abs(mt1.pose().getRotation().getDegrees() - chassisRotationThen.getDegrees()) % 360.0;
    if (yawErrorDeg > 180.0) {
      yawErrorDeg = 360.0 - yawErrorDeg;
    }

    if (yawErrorDeg > slot.yawCorrectionThresholdDegrees) {
      if (++slot.yawErrorStreak >= slot.yawCorrectionMinStreak) {
        Rotation2d correctedNow = mt1.pose().getRotation().plus(rotationSinceSample);
        chassis.resetHeading(correctedNow.getDegrees());
        resetPhotonHeadingBuffers(now, correctedNow);
        slot.yawErrorStreak = 0;
        return true;
      }
    } else {
      slot.yawErrorStreak = 0;
    }
    return false;
  }

  private void resetPhotonHeadingBuffers(double timestampSeconds, Rotation2d heading) {
    for (int i = 0; i < cameraSlots.size(); i++) {
      CameraSlot other = cameraSlots.get(i);
      if (other.photon != null) {
        other.photon.resetHeadingData(timestampSeconds, heading);
      }
    }
  }

  private void enqueueLimelightFrame(
      CameraSlot slot,
      LimelightFrame frame,
      Transform3d robotToCamera,
      boolean headingTrusted,
      double yawLatencySeconds) {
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

    telemetry.logTargetPoses(
        slot.targetPosesLogPath,
        tagPoses3d.isEmpty() ? kEmptyPoses3d : tagPoses3d.toArray(Pose3d[]::new));

    Translation2d centroid =
        knownTags > 0 ? new Translation2d(sumX / knownTags, sumY / knownTags) : null;
    double ambiguity = ambiguityCount > 0 ? ambiguitySum / ambiguityCount : 0.0;

    VisionMeasurement meas =
        new VisionMeasurement(
            frame.pose(),
            frame.timestampSeconds(),
            slot.cameraId,
            toPlanarTransform(robotToCamera),
            frame.tagCount(),
            frame.avgTagDistMeters(),
            ambiguity,
            centroid,
            headingTrusted,
            yawLatencySeconds,
            slot.trustScale);
    pendingMeasurements.add(new PendingMeasurement(meas, slot.poseLogPath));
  }

  private void pollPhotonCamera(CameraSlot slot, double now) {
    Transform3d robotToCamera =
        Objects.requireNonNull(
            slot.robotToCameraSupplier.get(),
            "robotToCameraSupplier returned null for camera " + slot.name);
    slot.photon.setRobotToCameraTransform(robotToCamera);
    slot.photon.addHeadingData(now, chassis.getEstimatedPose().getRotation());

    List<PhotonSolvedFrame> frames = slot.photon.pollUnreadFrames(slot.singleTagStrategy);
    for (int i = 0; i < frames.size(); i++) {
      PhotonSolvedFrame solved = frames.get(i);
      if (solved.estimatedPose() == null) {
        telemetry.logTargetPoses(slot.targetPosesLogPath, kEmptyPoses3d);
        continue;
      }

      Pose2d pose2d = solved.estimatedPose().toPose2d();
      List<PhotonTargetObservation> targets = solved.allTargets();
      int numTags = 0;
      double avgDist = 0.0;
      double sumX = 0.0;
      double sumY = 0.0;
      double maxAmbiguity = 0.0;
      List<Pose3d> targetPoses = new ArrayList<>(targets.size());
      Pose3d currentRobot3d = new Pose3d(chassis.getEstimatedPose());

      for (int t = 0; t < targets.size(); t++) {
        PhotonTargetObservation tgt = targets.get(t);
        targetPoses.add(
            currentRobot3d.transformBy(robotToCamera).transformBy(tgt.bestCameraToTarget()));
        if (Double.isFinite(tgt.poseAmbiguity()) && tgt.poseAmbiguity() > maxAmbiguity) {
          maxAmbiguity = tgt.poseAmbiguity();
        }
        Optional<Pose3d> tagPoseOpt = tagLayout.getTagPose(tgt.fiducialId());
        if (tagPoseOpt.isPresent()) {
          Pose3d tagPose = tagPoseOpt.get();
          numTags++;
          avgDist += tagPose.toPose2d().getTranslation().getDistance(pose2d.getTranslation());
          sumX += tagPose.getX();
          sumY += tagPose.getY();
        }
      }

      telemetry.logTargetPoses(
          slot.targetPosesLogPath,
          targetPoses.isEmpty() ? kEmptyPoses3d : targetPoses.toArray(Pose3d[]::new));

      if (numTags <= 0) {
        continue;
      }
      avgDist /= numTags;
      Translation2d centroid = new Translation2d(sumX / numTags, sumY / numTags);
      boolean headingTrusted = solved.isMultiTagCoproc() && numTags >= 2;
      double ambiguity = (solved.isMultiTagCoproc() || solved.isTrigSolve()) ? 0.0 : maxAmbiguity;
      double yawLag = solved.isTrigSolve() ? kPhotonTrigSolveYawLatencySeconds : 0.0;

      VisionMeasurement meas =
          new VisionMeasurement(
              pose2d,
              solved.timestampSeconds(),
              slot.cameraId,
              toPlanarTransform(robotToCamera),
              numTags,
              avgDist,
              ambiguity,
              centroid,
              headingTrusted,
              yawLag,
              slot.trustScale);
      pendingMeasurements.add(new PendingMeasurement(meas, slot.poseLogPath));
    }
  }

  /* ------------------------------------- ComplexTunable ------------------------------------- */

  @Override
  public String getTunableType() {
    return "OverVision";
  }

  @Override
  public void publishTunable(TunableTable table) {
    TunableConfig settingCfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
    TunableConfig readOnlyCfg = TunableConfig.of(TunableOption.IMMUTABLE, TunableOption.ALWAYS_GET);

    for (int i = 0; i < cameraSlots.size(); i++) {
      CameraSlot slot = cameraSlots.get(i);
      String prefix = slot.name + "/";
      table.publishDouble(
          prefix + "TrustScale",
          () -> slot.trustScale,
          v -> {
            if (Double.isFinite(v)) {
              slot.trustScale = clampTrustScale(v);
            }
          },
          settingCfg);
      table.publishBoolean(
          prefix + "Enabled", () -> slot.enabled, v -> slot.enabled = v, settingCfg);
      table.publishDouble(
          prefix + "LearnedOffset/X",
          () -> chassis.getLearnedCameraOffset(slot.cameraId).xMeters(),
          null,
          readOnlyCfg);
      table.publishDouble(
          prefix + "LearnedOffset/Y",
          () -> chassis.getLearnedCameraOffset(slot.cameraId).yMeters(),
          null,
          readOnlyCfg);
      table.publishDouble(
          prefix + "LearnedOffset/Yaw",
          () -> chassis.getLearnedCameraOffset(slot.cameraId).yawRadians(),
          null,
          readOnlyCfg);
    }
  }

  @Override
  public void close() {
    TunableRegistry.remove(this);
  }

  /* ------------------------------ Production hardware adapters ------------------------------ */

  private static final class HardwareLimelightSource implements LimelightSource {
    private static final RawTagObservation[] kEmptyFiducials = new RawTagObservation[0];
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

  private static final class HardwarePhotonSource implements PhotonSource {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

    HardwarePhotonSource(
        String cameraName, AprilTagFieldLayout tagLayout, Transform3d initialRobotToCamera) {
      this.camera = new PhotonCamera(cameraName);
      this.poseEstimator = new PhotonPoseEstimator(tagLayout, initialRobotToCamera);
    }

    @Override
    public void setRobotToCameraTransform(Transform3d robotToCamera) {
      poseEstimator.setRobotToCameraTransform(robotToCamera);
    }

    @Override
    public void addHeadingData(double timestampSeconds, Rotation2d heading) {
      poseEstimator.addHeadingData(timestampSeconds, heading);
    }

    @Override
    public void resetHeadingData(double timestampSeconds, Rotation2d heading) {
      poseEstimator.resetHeadingData(timestampSeconds, heading);
    }

    @Override
    public List<PhotonSolvedFrame> pollUnreadFrames(SingleTagStrategy singleTagStrategy) {
      List<PhotonPipelineResult> unread = camera.getAllUnreadResults();
      if (unread.isEmpty()) {
        return List.of();
      }
      List<PhotonSolvedFrame> out = new ArrayList<>(unread.size());
      for (PhotonPipelineResult result : unread) {
        Optional<EstimatedRobotPose> visionEst = poseEstimator.estimateCoprocMultiTagPose(result);
        if (visionEst.isEmpty()) {
          visionEst =
              singleTagStrategy == SingleTagStrategy.TRIG_SOLVE
                  ? poseEstimator.estimatePnpDistanceTrigSolvePose(result)
                  : poseEstimator.estimateLowestAmbiguityPose(result);
        }
        if (visionEst.isEmpty()) {
          out.add(
              new PhotonSolvedFrame(null, result.getTimestampSeconds(), false, false, List.of()));
          continue;
        }
        EstimatedRobotPose solved = visionEst.get();
        List<PhotonTrackedTarget> rawTargets = result.getTargets();
        List<PhotonTargetObservation> targets = new ArrayList<>(rawTargets.size());
        for (PhotonTrackedTarget t : rawTargets) {
          targets.add(
              new PhotonTargetObservation(
                  t.getFiducialId(), t.getBestCameraToTarget(), t.getPoseAmbiguity()));
        }
        out.add(
            new PhotonSolvedFrame(
                solved.estimatedPose,
                solved.timestampSeconds,
                solved.strategy == PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                solved.strategy == PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                targets));
      }
      return out;
    }
  }
}
