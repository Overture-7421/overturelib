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
import edu.wpi.first.wpilibj.DriverStation;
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

  public static class Defaults {
    public LimelightMode limelightMode = LimelightMode.MEGA_TAG_2;
    public LimelightModel limelightModel = null;
    public double imuAssistAlpha = 0.005;
    public double yawCorrectionThresholdDegrees = 5.0;
    public int yawCorrectionMinTags = 2;
    public int yawCorrectionMinStreak = 5;
    public double yawCorrectionMaxSpeedMetersPerSecond = 0.5;
    public SingleTagStrategy singleTagStrategy = SingleTagStrategy.LOWEST_AMBIGUITY;
    public double trustScale = 1.0;

    public Defaults() {}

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

  interface ChassisBridge {
    Pose2d getEstimatedPose();

    Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds);

    ChassisSpeeds getCurrentSpeeds();

    void resetHeading(double angleDegrees);

    boolean addVisionMeasurement(VisionMeasurement measurement);

    SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId);
  }

  @FunctionalInterface
  interface CameraFactory {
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
      (cfg, defaults, tagLayout, initialTransform) -> {
        if (cfg instanceof CameraConfig.Limelight ll) {
          return LimelightVisionCamera.fromConfig(ll, defaults, tagLayout, initialTransform, null);
        } else if (cfg instanceof CameraConfig.Photon pv) {
          return PhotonVisionCamera.fromConfig(pv, defaults, tagLayout, initialTransform, null);
        }
        throw new IllegalStateException("Unsupported CameraConfig subtype: " + cfg.getClass());
      };

  private record PendingMeasurement(VisionMeasurement measurement, String poseLogPath) {}

  private static final class CameraSlot {
    final int cameraId;
    final String name;
    final Supplier<Transform3d> robotToCameraSupplier;
    final String poseLogPath;
    final String targetPosesLogPath;
    final VisionCamera camera;

    double trustScale;
    boolean enabled;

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
  private final List<CameraSlot> cameraSlots = new ArrayList<>();
  private final Map<String, CameraSlot> slotsByName = new LinkedHashMap<>();
  private final List<PendingMeasurement> pendingMeasurements = new ArrayList<>();

  private boolean systemEnabled = true;

  public OverVision(
      AprilTagFieldLayout tagLayout, SwerveChassis chassis, List<CameraConfig> cameras) {
    this(tagLayout, chassis, new Defaults(), cameras);
  }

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
        DriverStation::isEnabled,
        throttleWhenDisabledEntry::get,
        Timer::getFPGATimestamp);
  }

  OverVision(
      AprilTagFieldLayout tagLayout,
      ChassisBridge chassis,
      Defaults defaults,
      List<CameraConfig> cameras,
      CameraFactory cameraFactory,
      BooleanSupplier robotEnabledSupplier,
      BooleanSupplier throttleWhenDisabledSupplier,
      DoubleSupplier clockSecondsSupplier) {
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

  private static Transform2d toPlanarTransform(Transform3d transform3d) {
    return new Transform2d(
        transform3d.getX(), transform3d.getY(), transform3d.getRotation().toRotation2d());
  }

  public void setEnabled(boolean enabled) {
    this.systemEnabled = enabled;
  }

  public boolean isEnabled() {
    return systemEnabled;
  }

  public void setCameraEnabled(String cameraName, boolean enabled) {
    CameraSlot slot = requireCamera(cameraName);
    if (slot.enabled != enabled) {
      slot.enabled = enabled;
      setChildTunableChanged(slot.name + "/Enabled");
    }
  }

  public boolean isCameraEnabled(String cameraName) {
    return requireCamera(cameraName).enabled;
  }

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

  public double getCameraTrustScale(String cameraName) {
    return requireCamera(cameraName).trustScale;
  }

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
      pollCamera(slot, now, robotEnabled, throttleDisabled);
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
  }

  private void pollCamera(
      CameraSlot slot, double now, boolean robotEnabled, boolean throttleDisabled) {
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
            robotToCamera);
    VisionCamera.PollResult result = slot.camera.poll(ctx);

    if (result.headingCorrection().isPresent()) {
      Rotation2d correctedNow = result.headingCorrection().get();
      chassis.resetHeading(correctedNow.getDegrees());
      resetCameraHeadingBuffers(now, correctedNow);
      return;
    }
    if (result.clearTargetPoses()) {
      Logging.logPoses(slot.targetPosesLogPath, kEmptyPoses3d, Logging.Destination.BOTH);
    }

    Transform2d planarTransform = toPlanarTransform(robotToCamera);
    List<VisionCamera.Observation> observations = result.observations();
    for (int i = 0; i < observations.size(); i++) {
      VisionCamera.Observation obs = observations.get(i);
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
  }

  private void resetCameraHeadingBuffers(double timestampSeconds, Rotation2d heading) {
    for (int i = 0; i < cameraSlots.size(); i++) {
      cameraSlots.get(i).camera.resetHeadingData(timestampSeconds, heading);
    }
  }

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
    Tunables.remove(this);
  }
}
