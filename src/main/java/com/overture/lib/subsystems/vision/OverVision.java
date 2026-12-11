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
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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

/**
 * Vendor-agnostic AprilTag vision subsystem managing an arbitrary list of {@link VisionCamera}
 * adapters and feeding chronologically sorted {@link VisionMeasurement}s to {@link SwerveChassis}.
 */
public class OverVision extends SubsystemBase implements ComplexTunable, AutoCloseable {
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];
  private static final double kTargetFreshnessSeconds = 0.25;

  /**
   * Shared fallback settings inherited by every camera in {@link OverVision} that does not override
   * that setting on its own {@link CameraConfig}. Construct and customize this when multiple
   * cameras share the same Limelight model, yaw watchdog settings, or single-tag strategy.
   */
  public static class Defaults {
    /** Default Limelight pipeline mode while enabled ({@link LimelightMode#MEGA_TAG_2}). */
    public LimelightMode limelightMode = LimelightMode.MEGA_TAG_2;

    /**
     * Default Limelight hardware model used for MegaTag2 yaw-latency noise shaping ({@code null}
     * uses {@link LimelightModel#kDefaultYawLatencySeconds}).
     */
    public LimelightModel limelightModel = null;

    /** Default Limelight Mode 4 IMU-assist complementary filter alpha. */
    public double imuAssistAlpha = 0.005;

    /** Default MegaTag1 yaw watchdog disagreement threshold, in degrees. */
    public double yawCorrectionThresholdDegrees = 5.0;

    /** Default minimum visible AprilTags required for the MegaTag1 yaw watchdog. */
    public int yawCorrectionMinTags = 2;

    /** Default consecutive disagreeing frames required before the yaw watchdog snaps heading. */
    public int yawCorrectionMinStreak = 5;

    /** Default maximum chassis translation speed under which the yaw watchdog may act, in m/s. */
    public double yawCorrectionMaxSpeedMetersPerSecond = 0.5;

    /** Default PhotonVision single-tag fallback strategy. */
    public SingleTagStrategy singleTagStrategy = SingleTagStrategy.LOWEST_AMBIGUITY;

    /** Default per-camera vision trust multiplier ({@code 1.0} = nominal). */
    public double trustScale = 1.0;

    /**
     * Constructs shared vision defaults with standard values. Customize fields and pass to {@link
     * OverVision#OverVision(Field, SwerveChassis, Defaults, List)} when changing shared defaults
     * across all cameras.
     */
    public Defaults() {}

    /**
     * Constructs a sanitized copy of another {@code Defaults} instance. Used internally by {@link
     * OverVision} to snapshot settings at construction time.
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

  /** Package-private seam connecting {@link OverVision} to {@link SwerveChassis} or test fakes. */
  interface ChassisBridge {
    /** Returns the latest estimated field pose of the robot. */
    Pose2d getEstimatedPose();

    /** Samples the historical robot pose at {@code timestampSeconds}. */
    Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds);

    /** Returns the latest measured robot-relative chassis velocities. */
    ChassisSpeeds getCurrentSpeeds();

    /** Resets the chassis estimated heading to {@code angleDegrees}. */
    void resetHeading(double angleDegrees);

    /** Fuses a timestamped {@link VisionMeasurement} into the pose estimator. */
    boolean addVisionMeasurement(VisionMeasurement measurement);

    /** Returns the online-learned mounting offset for camera index {@code cameraId}. */
    SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId);
  }

  /** Factory creating vendor {@link VisionCamera} adapters from typed {@link CameraConfig}s. */
  @FunctionalInterface
  interface CameraFactory {
    /**
     * Creates one camera adapter for {@code config} initialized at {@code initialRobotToCamera}.
     */
    VisionCamera create(
        CameraConfig config,
        Defaults defaults,
        AprilTagFieldLayout tagLayout,
        Transform3d initialRobotToCamera);
  }

  private static final BooleanEntry throttleWhenDisabledEntry =
      NetworkTableInstance.getDefault()
          .getBooleanTopic("/Vision/ThrottleWhenDisabled")
          .getEntry(true);

  static {
    throttleWhenDisabledEntry.set(true);
  }

  private static final CameraFactory kDefaultCameraFactory =
      (cfg, defaults, tagLayout, initialTransform) ->
          cfg instanceof CameraConfig.Limelight
              ? LimelightVisionCamera.fromConfig(
                  (CameraConfig.Limelight) cfg, defaults, tagLayout, initialTransform, null)
              : PhotonVisionCamera.fromConfig(
                  (CameraConfig.Photon) cfg, defaults, tagLayout, initialTransform, null);

  /**
   * Timestamped vision measurement paired with its camera telemetry path for chronological sorting.
   */
  private record PendingMeasurement(VisionMeasurement measurement, String poseLogPath) {}

  /** Per-camera runtime state, tunables, and adapter owned by {@link OverVision}. */
  private static final class CameraSlot {
    final int cameraId;
    final String name;
    final Supplier<Transform3d> robotToCameraSupplier;
    final String poseLogPath;
    final String targetPosesLogPath;
    final VisionCamera camera;

    double trustScale;
    boolean enabled;
    int lastTagCount = 0;
    double lastObservationTimestampSec = Double.NaN;

    /** Creates a runtime slot binding camera index, log paths, trust scale, and adapter. */
    CameraSlot(int cameraId, CameraConfig cfg, Defaults defaults, VisionCamera camera) {
      this.cameraId = cameraId;
      this.name = cfg.getName();
      this.robotToCameraSupplier = cfg.getRobotToCameraSupplier();
      this.poseLogPath = "/Vision/" + name + "/Pose";
      this.targetPosesLogPath = "/Vision/" + name + "/TargetPoses";
      this.camera = Objects.requireNonNull(camera, "camera");
      this.trustScale =
          cfg.getTrustScale() != null
              ? clampTrustScale(cfg.getTrustScale())
              : clampTrustScale(defaults.trustScale);
      this.enabled = cfg.isEnabled();
    }
  }

  private final ChassisBridge chassis;
  private final BooleanSupplier robotEnabledSupplier;
  private final BooleanSupplier throttleWhenDisabledSupplier;
  private final DoubleSupplier clockSecondsSupplier;
  private final BooleanSupplier redAllianceSupplier;
  private final List<CameraSlot> cameraSlots = new ArrayList<>();
  private final Map<String, CameraSlot> slotsByName = new LinkedHashMap<>();
  private final List<PendingMeasurement> pendingMeasurements = new ArrayList<>();

  private boolean systemEnabled = true;

  /**
   * Constructs an {@code OverVision} subsystem with default camera settings and registers it with
   * the WPILib command scheduler. Build one instance in {@code RobotContainer} (or a thin {@code
   * Vision} wrapper) to manage all AprilTag cameras on the robot.
   *
   * @param tagLayout official WPILib AprilTag {@link AprilTagFieldLayout} layout for the season
   * @param chassis drivetrain receiving fused pose measurements and supplying heading/velocity
   * @param cameras list of {@link CameraConfig} entries (Limelight and/or PhotonVision)
   * @throws IllegalArgumentException if two cameras share the same name
   */
  public OverVision(
      AprilTagFieldLayout tagLayout, SwerveChassis chassis, List<CameraConfig> cameras) {
    this(tagLayout, chassis, new Defaults(), cameras);
  }

  /**
   * Constructs an {@code OverVision} subsystem with custom shared {@link Defaults} and registers it
   * with the WPILib command scheduler. Use this overload when overriding shared defaults such as
   * the MegaTag1 yaw watchdog threshold or default PhotonVision single-tag strategy.
   *
   * @param tagLayout official WPILib AprilTag {@link AprilTagFieldLayout} layout for the season
   * @param chassis drivetrain receiving fused pose measurements and supplying heading/velocity
   * @param defaults shared fallback settings for cameras that leave optional fields unset
   * @param cameras list of {@link CameraConfig} entries (Limelight and/or PhotonVision)
   * @throws IllegalArgumentException if two cameras share the same name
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
        kDefaultCameraFactory,
        RobotState::isEnabled,
        throttleWhenDisabledEntry::get,
        Timer::getFPGATimestamp,
        UtilityFunctions::isRedAlliance);
  }

  /** Package-private constructor injecting chassis bridge, camera factory, and clock for tests. */
  OverVision(
      AprilTagFieldLayout tagLayout,
      ChassisBridge chassis,
      Defaults defaults,
      List<CameraConfig> cameras,
      CameraFactory cameraFactory,
      BooleanSupplier robotEnabledSupplier,
      BooleanSupplier throttleWhenDisabledSupplier,
      DoubleSupplier clockSecondsSupplier) {
    this(
        tagLayout,
        chassis,
        defaults,
        cameras,
        cameraFactory,
        robotEnabledSupplier,
        throttleWhenDisabledSupplier,
        clockSecondsSupplier,
        () -> false);
  }

  /** Package-private full constructor injecting alliance state as well for unit tests. */
  OverVision(
      AprilTagFieldLayout tagLayout,
      ChassisBridge chassis,
      Defaults defaults,
      List<CameraConfig> cameras,
      CameraFactory cameraFactory,
      BooleanSupplier robotEnabledSupplier,
      BooleanSupplier throttleWhenDisabledSupplier,
      DoubleSupplier clockSecondsSupplier,
      BooleanSupplier redAllianceSupplier) {
    Objects.requireNonNull(tagLayout, "tagLayout");
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    Defaults safeDefaults = new Defaults(Objects.requireNonNull(defaults, "defaults"));
    Objects.requireNonNull(cameras, "cameras");
    Objects.requireNonNull(cameraFactory, "cameraFactory");
    this.robotEnabledSupplier =
        Objects.requireNonNull(robotEnabledSupplier, "robotEnabledSupplier");
    this.throttleWhenDisabledSupplier =
        Objects.requireNonNull(throttleWhenDisabledSupplier, "throttleWhenDisabledSupplier");
    this.clockSecondsSupplier =
        Objects.requireNonNull(clockSecondsSupplier, "clockSecondsSupplier");
    this.redAllianceSupplier = Objects.requireNonNull(redAllianceSupplier, "redAllianceSupplier");

    registerCameras(tagLayout, safeDefaults, cameras, cameraFactory);
    Tunables.remove("/Vision");
    Tunables.publish("/Vision", this);
  }

  /** Validates unique camera names, snapshots configs, and builds runtime {@link CameraSlot}s. */
  private void registerCameras(
      AprilTagFieldLayout tagLayout,
      Defaults safeDefaults,
      List<CameraConfig> cameras,
      CameraFactory cameraFactory) {
    Set<String> seenNames = new HashSet<>();
    for (int i = 0; i < cameras.size(); i++) {
      CameraConfig rawCfg = Objects.requireNonNull(cameras.get(i), "cameras[" + i + "]");
      CameraConfig cfg = rawCfg.copy();
      if (!seenNames.add(cfg.getName())) {
        throw new IllegalArgumentException("Duplicate camera name in OverVision: " + cfg.getName());
      }
      Transform3d initialTransform =
          Objects.requireNonNull(
              cfg.getRobotToCameraSupplier().get(),
              "robotToCameraSupplier returned null for camera " + cfg.getName());
      VisionCamera camera = cameraFactory.create(cfg, safeDefaults, tagLayout, initialTransform);
      CameraSlot slot = new CameraSlot(i, cfg, safeDefaults, camera);
      cameraSlots.add(slot);
      slotsByName.put(slot.name, slot);
    }
  }

  /** Adapts a {@link SwerveChassis} to the narrow {@link ChassisBridge} seam. */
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

  /** Clamps camera trust scale to {@code [0.1, 10.0]}, defaulting to {@code 1.0} if non-finite. */
  private static double clampTrustScale(double trustScale) {
    return Double.isFinite(trustScale) ? MathUtil.clamp(trustScale, 0.1, 10.0) : 1.0;
  }

  /** Projects a 3D robot-to-camera mount transform onto the planar X/Y/yaw transform. */
  private static Transform2d toPlanarTransform(Transform3d transform3d) {
    return new Transform2d(
        transform3d.getX(), transform3d.getY(), transform3d.getRotation().toRotation2d());
  }

  /**
   * Enables or disables all vision processing across every camera. Use this for a driver kill
   * switch or pit test when you want to run purely on wheel odometry without vision corrections.
   *
   * @param enabled {@code true} to poll cameras and feed measurements, {@code false} to pause all
   *     cameras
   */
  public void setEnabled(boolean enabled) {
    this.systemEnabled = enabled;
  }

  /**
   * Returns whether the overall vision subsystem is currently enabled. Use this for dashboard
   * indicators or conditional behavior when vision has been toggled off.
   *
   * @return {@code true} if vision polling is active
   */
  public boolean isEnabled() {
    return systemEnabled;
  }

  /**
   * Enables or disables a single camera by name at runtime and syncs its dashboard tunable. Use
   * this if a specific camera is obstructed by a mechanism (for example, while holding a large game
   * piece) or damaged mid-match.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @param enabled {@code true} to poll this camera, {@code false} to skip it
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public void setCameraEnabled(String cameraName, boolean enabled) {
    CameraSlot slot = requireCamera(cameraName);
    if (slot.enabled != enabled) {
      slot.enabled = enabled;
      setChildTunableChanged(slot.name + "/Enabled");
    }
  }

  /**
   * Returns whether the named camera is currently enabled. Use this in diagnostics or mechanism
   * guards that inspect individual camera state.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @return {@code true} if the camera is enabled
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public boolean isCameraEnabled(String cameraName) {
    return requireCamera(cameraName).enabled;
  }

  /**
   * Adjusts a single camera's vision trust multiplier (clamped to {@code [0.1, 10.0]}) at runtime
   * and syncs its dashboard tunable. Use this to temporarily down-weight a camera during vibrating
   * mechanisms or tune relative camera confidence on the fly.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @param trustScale positive trust multiplier ({@code 1.0} = nominal, higher trusts more)
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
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
   * Returns the current trust multiplier for the named camera. Use this to inspect live or
   * dashboard-adjusted camera weighting.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @return trust multiplier in {@code [0.1, 10.0]}
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public double getCameraTrustScale(String cameraName) {
    return requireCamera(cameraName).trustScale;
  }

  /**
   * Returns the total number of cameras managed by this {@code OverVision} instance. Use this in
   * diagnostics or startup checks.
   *
   * @return configured camera count
   */
  public int getCameraCount() {
    return cameraSlots.size();
  }

  /**
   * Returns {@code true} when vision is enabled and at least one enabled camera currently sees a
   * fresh AprilTag target (within {@value #kTargetFreshnessSeconds} s). Use this for LED target
   * lock indicators or robot readiness checks without calling {@code LimelightHelpers}.
   *
   * @return {@code true} if any enabled camera has a fresh AprilTag target
   */
  public boolean hasAnyTarget() {
    if (!systemEnabled) {
      return false;
    }
    double now = clockSecondsSupplier.getAsDouble();
    for (int i = 0; i < cameraSlots.size(); i++) {
      if (isSlotTargetFresh(cameraSlots.get(i), now)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Returns {@code true} when the named camera is enabled and has a fresh AprilTag target. Use this
   * when checking visibility on a specific scoring or intake camera.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @return {@code true} if that camera currently has a fresh target
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public boolean hasTarget(String cameraName) {
    return systemEnabled
        && isSlotTargetFresh(requireCamera(cameraName), clockSecondsSupplier.getAsDouble());
  }

  /**
   * Returns the number of visible AprilTags most recently observed by {@code cameraName}, or {@code
   * 0} if disabled, unseen, or stale beyond {@value #kTargetFreshnessSeconds} s.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @return visible AprilTag count
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public int getCameraTagCount(String cameraName) {
    CameraSlot slot = requireCamera(cameraName);
    return (systemEnabled && isSlotTargetFresh(slot, clockSecondsSupplier.getAsDouble()))
        ? slot.lastTagCount
        : 0;
  }

  /**
   * Returns the elapsed time in seconds since {@code cameraName} last produced a valid AprilTag
   * observation, or {@link Double#POSITIVE_INFINITY} if it has never observed a tag.
   *
   * @param cameraName name given to the camera's {@link CameraConfig}
   * @return age of the latest observation in seconds, or {@code POSITIVE_INFINITY}
   * @throws IllegalArgumentException if {@code cameraName} does not match any configured camera
   */
  public double getCameraObservationAgeSeconds(String cameraName) {
    CameraSlot slot = requireCamera(cameraName);
    if (!Double.isFinite(slot.lastObservationTimestampSec)) {
      return Double.POSITIVE_INFINITY;
    }
    return Math.max(0.0, clockSecondsSupplier.getAsDouble() - slot.lastObservationTimestampSec);
  }

  /** Returns whether {@code slot} is enabled and saw at least one tag within freshness window. */
  private static boolean isSlotTargetFresh(CameraSlot slot, double now) {
    return slot.enabled
        && slot.lastTagCount > 0
        && Double.isFinite(slot.lastObservationTimestampSec)
        && (now - slot.lastObservationTimestampSec) <= kTargetFreshnessSeconds;
  }

  /**
   * Looks up a registered {@link CameraSlot} by name or throws {@link IllegalArgumentException}.
   */
  private CameraSlot requireCamera(String cameraName) {
    Objects.requireNonNull(cameraName, "cameraName");
    CameraSlot slot = slotsByName.get(cameraName);
    if (slot == null) {
      throw new IllegalArgumentException("Unknown camera name: " + cameraName);
    }
    return slot;
  }

  /**
   * Polls every enabled camera, sorts all new observations chronologically, feeds them into {@link
   * SwerveChassis#addVisionMeasurement}, and logs camera poses and visible tag poses. Called
   * automatically each tick by the WPILib command scheduler.
   */
  @Override
  public void periodic() {
    if (!systemEnabled) {
      Logging.logBoolean("/Vision/HasAnyTarget", false, Logging.Destination.BOTH);
      return;
    }

    double now = clockSecondsSupplier.getAsDouble();
    boolean robotEnabled = robotEnabledSupplier.getAsBoolean();
    boolean throttleDisabled = !robotEnabled && throttleWhenDisabledSupplier.getAsBoolean();
    boolean redAlliance = redAllianceSupplier.getAsBoolean();

    pendingMeasurements.clear();

    for (int i = 0; i < cameraSlots.size(); i++) {
      CameraSlot slot = cameraSlots.get(i);
      if (!slot.enabled) {
        slot.lastTagCount = 0;
        continue;
      }
      pollCamera(slot, now, robotEnabled, throttleDisabled, redAlliance);
    }

    if (pendingMeasurements.size() > 1) {
      pendingMeasurements.sort(Comparator.comparingDouble(p -> p.measurement().timestampSeconds()));
    }

    for (int i = 0; i < pendingMeasurements.size(); i++) {
      PendingMeasurement pending = pendingMeasurements.get(i);
      VisionMeasurement meas = pending.measurement();
      chassis.addVisionMeasurement(meas);
      double latency = Math.max(0.0, now - meas.timestampSeconds());
      Logging.logPose(pending.poseLogPath(), meas.pose(), latency, Logging.Destination.BOTH);
    }
    Logging.logBoolean("/Vision/HasAnyTarget", hasAnyTarget(), Logging.Destination.BOTH);
  }

  /** Polls one enabled camera, applies any yaw watchdog snap, and queues pose observations. */
  private void pollCamera(
      CameraSlot slot,
      double now,
      boolean robotEnabled,
      boolean throttleDisabled,
      boolean redAlliance) {
    Transform3d robotToCamera =
        Objects.requireNonNull(
            slot.robotToCameraSupplier.get(),
            "robotToCameraSupplier returned null for camera " + slot.name);
    VisionCamera.Context ctx =
        new VisionCamera.Context(
            now,
            robotEnabled,
            throttleDisabled,
            chassis.getEstimatedPose(),
            chassis.getCurrentSpeeds(),
            chassis::getEstimatedPoseAt,
            robotToCamera,
            redAlliance);
    VisionCamera.PollResult result = slot.camera.poll(ctx);

    if (result.headingCorrection().isPresent()) {
      Rotation2d correctedNow = result.headingCorrection().get();
      chassis.resetHeading(correctedNow.getDegrees());
      resetCameraHeadingBuffers(now, correctedNow);
      return;
    }
    if (result.clearTargetPoses()) {
      slot.lastTagCount = 0;
      Logging.logPoses(slot.targetPosesLogPath, kEmptyPoses3d, Logging.Destination.BOTH);
    }
    enqueueObservations(slot, now, toPlanarTransform(robotToCamera), result.observations());
  }

  /** Logs visible target poses and queues normalized {@link VisionMeasurement}s for fusion. */
  private void enqueueObservations(
      CameraSlot slot,
      double now,
      Transform2d planarTransform,
      List<VisionCamera.Observation> observations) {
    int maxTags = 0;
    for (int i = 0; i < observations.size(); i++) {
      VisionCamera.Observation obs = observations.get(i);
      maxTags = Math.max(maxTags, obs.tagCount());
      Logging.logPoses(slot.targetPosesLogPath, obs.targetPoses(), Logging.Destination.BOTH);
      VisionMeasurement meas =
          new VisionMeasurement(
              obs.pose(),
              obs.timestampSeconds(),
              slot.cameraId,
              planarTransform,
              obs.tagCount(),
              obs.avgTagDistMeters(),
              obs.ambiguity(),
              obs.targetCentroid(),
              obs.headingTrusted(),
              obs.yawLatencySeconds(),
              slot.trustScale);
      pendingMeasurements.add(new PendingMeasurement(meas, slot.poseLogPath));
    }
    if (maxTags > 0) {
      slot.lastTagCount = maxTags;
      slot.lastObservationTimestampSec = now;
    }
  }

  /** Resets gyro heading history buffers on all cameras after a yaw watchdog snap. */
  private void resetCameraHeadingBuffers(double timestampSeconds, Rotation2d heading) {
    for (int i = 0; i < cameraSlots.size(); i++) {
      cameraSlots.get(i).camera.resetHeadingData(timestampSeconds, heading);
    }
  }

  /**
   * Returns the WPILib Tunables type identifier ({@code "OverVision"}). Called automatically by
   * {@code Tunables.publish(...)}.
   *
   * @return tunable type name
   */
  @Override
  public String getTunableType() {
    return "OverVision";
  }

  /**
   * Publishes per-camera {@code TrustScale}, {@code Enabled}, and read-only {@code LearnedOffset}
   * dashboard entries under {@code /Vision}. Called automatically during construction.
   *
   * @param table destination tunable table
   */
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

  /**
   * Removes this subsystem's tunable entries from {@link Tunables}. Use in JUnit tests or cleanup
   * when disposing of an {@code OverVision} instance.
   */
  @Override
  public void close() {
    Tunables.remove(this);
  }
}
