// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.math.geometry.Transform3d;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Configuration for one camera managed by {@link OverVision}.
 *
 * <p>Every camera requires a unique coprocessor {@code name}, a {@link CameraKind}, and a {@code
 * robotToCamera} transform (either fixed or supplied dynamically, e.g. for a turret-mounted
 * camera). Optional tuning parameters left unset inherit from {@link OverVision.Defaults}.
 */
public final class CameraConfig {
  private final String name;
  private final CameraKind kind;
  private final Supplier<Transform3d> robotToCameraSupplier;

  private LimelightMode limelightMode;
  private LimelightModel limelightModel;
  private Double imuAssistAlpha;
  private Double yawCorrectionThresholdDegrees;
  private Integer yawCorrectionMinTags;
  private Integer yawCorrectionMinStreak;
  private Double yawCorrectionMaxSpeedMetersPerSecond;
  private SingleTagStrategy singleTagStrategy;
  private Double trustScale;
  private boolean enabled = true;

  /**
   * Constructs a camera configuration with a fixed robot-to-camera transform.
   *
   * @param name coprocessor camera name (e.g. {@code "limelight-left"} or {@code "camRight"})
   * @param kind whether this camera is a Limelight or PhotonVision camera
   * @param robotToCamera transform from the center of the robot to the camera mount
   */
  public CameraConfig(String name, CameraKind kind, Transform3d robotToCamera) {
    Objects.requireNonNull(robotToCamera, "robotToCamera");
    this.name = validateName(name);
    this.kind = Objects.requireNonNull(kind, "kind");
    this.robotToCameraSupplier = () -> robotToCamera;
  }

  /**
   * Constructs a camera configuration with a dynamic robot-to-camera transform supplier (for
   * example, a camera mounted on a turret or elevator).
   *
   * @param name coprocessor camera name
   * @param kind whether this camera is a Limelight or PhotonVision camera
   * @param robotToCameraSupplier supplier returning the current robot-to-camera transform
   */
  public CameraConfig(String name, CameraKind kind, Supplier<Transform3d> robotToCameraSupplier) {
    this.name = validateName(name);
    this.kind = Objects.requireNonNull(kind, "kind");
    this.robotToCameraSupplier =
        Objects.requireNonNull(robotToCameraSupplier, "robotToCameraSupplier");
    Objects.requireNonNull(
        robotToCameraSupplier.get(), "robotToCameraSupplier returned null initial transform");
  }

  /**
   * Copies another camera configuration by value.
   *
   * @param other configuration to copy
   */
  public CameraConfig(CameraConfig other) {
    Objects.requireNonNull(other, "other");
    this.name = other.name;
    this.kind = other.kind;
    this.robotToCameraSupplier = other.robotToCameraSupplier;
    this.limelightMode = other.limelightMode;
    this.limelightModel = other.limelightModel;
    this.imuAssistAlpha = other.imuAssistAlpha;
    this.yawCorrectionThresholdDegrees = other.yawCorrectionThresholdDegrees;
    this.yawCorrectionMinTags = other.yawCorrectionMinTags;
    this.yawCorrectionMinStreak = other.yawCorrectionMinStreak;
    this.yawCorrectionMaxSpeedMetersPerSecond = other.yawCorrectionMaxSpeedMetersPerSecond;
    this.singleTagStrategy = other.singleTagStrategy;
    this.trustScale = other.trustScale;
    this.enabled = other.enabled;
  }

  private static String validateName(String name) {
    Objects.requireNonNull(name, "name");
    String trimmed = name.trim();
    if (trimmed.isEmpty()) {
      throw new IllegalArgumentException("Camera name must not be blank");
    }
    return trimmed;
  }

  /**
   * Overrides the Limelight botpose mode for this camera.
   *
   * @param mode {@link LimelightMode#MEGA_TAG_1} or {@link LimelightMode#MEGA_TAG_2}
   * @return this configuration for chaining
   */
  public CameraConfig withLimelightMode(LimelightMode mode) {
    this.limelightMode = mode;
    return this;
  }

  /**
   * Specifies the Limelight hardware model so MegaTag2 cross-range uncertainty reflects its yaw
   * latency while turning.
   *
   * @param model Limelight model (e.g. {@link LimelightModel#LL3G} or {@link LimelightModel#LL4})
   * @return this configuration for chaining
   */
  public CameraConfig withLimelightModel(LimelightModel model) {
    this.limelightModel = model;
    return this;
  }

  /**
   * Overrides the Limelight Mode 4 IMU assist complementary filter alpha for this camera.
   *
   * @param alpha assist alpha (e.g. {@code 0.005})
   * @return this configuration for chaining
   */
  public CameraConfig withImuAssistAlpha(double alpha) {
    this.imuAssistAlpha = alpha;
    return this;
  }

  /**
   * Overrides the MegaTag1 yaw watchdog threshold for this camera, in degrees.
   *
   * @param thresholdDegrees disagreement threshold, in degrees
   * @return this configuration for chaining
   */
  public CameraConfig withYawCorrectionThresholdDegrees(double thresholdDegrees) {
    this.yawCorrectionThresholdDegrees = thresholdDegrees;
    return this;
  }

  /**
   * Overrides the minimum tag count required by the MegaTag1 yaw watchdog for this camera.
   *
   * @param minTags minimum visible tags
   * @return this configuration for chaining
   */
  public CameraConfig withYawCorrectionMinTags(int minTags) {
    this.yawCorrectionMinTags = minTags;
    return this;
  }

  /**
   * Overrides the consecutive disagreeing frames required before the MegaTag1 yaw watchdog snaps
   * heading.
   *
   * @param minStreak consecutive frame count
   * @return this configuration for chaining
   */
  public CameraConfig withYawCorrectionMinStreak(int minStreak) {
    this.yawCorrectionMinStreak = minStreak;
    return this;
  }

  /**
   * Overrides the maximum chassis translation speed under which the MegaTag1 yaw watchdog may act,
   * in meters per second.
   *
   * @param maxSpeedMetersPerSecond maximum speed, in {@code m/s}
   * @return this configuration for chaining
   */
  public CameraConfig withYawCorrectionMaxSpeedMetersPerSecond(double maxSpeedMetersPerSecond) {
    this.yawCorrectionMaxSpeedMetersPerSecond = maxSpeedMetersPerSecond;
    return this;
  }

  /**
   * Overrides the PhotonVision single-tag fallback strategy for this camera.
   *
   * @param strategy {@link SingleTagStrategy#LOWEST_AMBIGUITY} or {@link
   *     SingleTagStrategy#TRIG_SOLVE}
   * @return this configuration for chaining
   */
  public CameraConfig withSingleTagStrategy(SingleTagStrategy strategy) {
    this.singleTagStrategy = strategy;
    return this;
  }

  /**
   * Overrides the initial trust multiplier for this camera ({@code 1.0} = nominal, {@code > 1.0}
   * trusts this camera more, {@code < 1.0} trusts it less).
   *
   * @param trustScale positive trust multiplier
   * @return this configuration for chaining
   */
  public CameraConfig withTrustScale(double trustScale) {
    this.trustScale = trustScale;
    return this;
  }

  /**
   * Sets whether this camera starts enabled.
   *
   * @param enabled initial enabled state
   * @return this configuration for chaining
   */
  public CameraConfig withEnabled(boolean enabled) {
    this.enabled = enabled;
    return this;
  }

  /**
   * Returns the coprocessor camera name.
   *
   * @return camera name
   */
  public String getName() {
    return name;
  }

  /**
   * Returns the camera kind.
   *
   * @return camera kind
   */
  public CameraKind getKind() {
    return kind;
  }

  /**
   * Returns the robot-to-camera transform supplier.
   *
   * @return transform supplier
   */
  public Supplier<Transform3d> getRobotToCameraSupplier() {
    return robotToCameraSupplier;
  }

  /**
   * Returns the per-camera Limelight mode override, or {@code null} if inheriting defaults.
   *
   * @return Limelight mode override, or {@code null}
   */
  public LimelightMode getLimelightMode() {
    return limelightMode;
  }

  /**
   * Returns the per-camera Limelight hardware model override, or {@code null} if inheriting
   * defaults.
   *
   * @return Limelight model override, or {@code null}
   */
  public LimelightModel getLimelightModel() {
    return limelightModel;
  }

  /**
   * Returns the per-camera IMU assist alpha override, or {@code null} if inheriting defaults.
   *
   * @return IMU assist alpha override, or {@code null}
   */
  public Double getImuAssistAlpha() {
    return imuAssistAlpha;
  }

  /**
   * Returns the per-camera yaw watchdog threshold override in degrees, or {@code null} if
   * inheriting defaults.
   *
   * @return yaw watchdog threshold override, or {@code null}
   */
  public Double getYawCorrectionThresholdDegrees() {
    return yawCorrectionThresholdDegrees;
  }

  /**
   * Returns the per-camera yaw watchdog minimum tag count override, or {@code null} if inheriting
   * defaults.
   *
   * @return minimum tag count override, or {@code null}
   */
  public Integer getYawCorrectionMinTags() {
    return yawCorrectionMinTags;
  }

  /**
   * Returns the per-camera yaw watchdog streak override, or {@code null} if inheriting defaults.
   *
   * @return streak override, or {@code null}
   */
  public Integer getYawCorrectionMinStreak() {
    return yawCorrectionMinStreak;
  }

  /**
   * Returns the per-camera yaw watchdog max speed override in {@code m/s}, or {@code null} if
   * inheriting defaults.
   *
   * @return max speed override, or {@code null}
   */
  public Double getYawCorrectionMaxSpeedMetersPerSecond() {
    return yawCorrectionMaxSpeedMetersPerSecond;
  }

  /**
   * Returns the per-camera PhotonVision single-tag strategy override, or {@code null} if inheriting
   * defaults.
   *
   * @return single-tag strategy override, or {@code null}
   */
  public SingleTagStrategy getSingleTagStrategy() {
    return singleTagStrategy;
  }

  /**
   * Returns the per-camera trust scale override, or {@code null} if inheriting defaults.
   *
   * @return trust scale override, or {@code null}
   */
  public Double getTrustScale() {
    return trustScale;
  }

  /**
   * Returns whether this camera is configured to start enabled.
   *
   * @return initial enabled flag
   */
  public boolean isEnabled() {
    return enabled;
  }
}
