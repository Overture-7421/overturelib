// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.math.geometry.Transform3d;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Typed configuration for one AprilTag camera managed by {@link OverVision}.
 *
 * <p>Create a camera via {@link #limelight(String, Transform3d)} or {@link #photon(String,
 * Transform3d)} (or their {@link Supplier} overloads for turret- or elevator-mounted cameras). Each
 * typed subclass exposes only the settings valid for that vendor; optional parameters left unset
 * inherit from {@link OverVision.Defaults}.
 */
public abstract sealed class CameraConfig permits CameraConfig.Limelight, CameraConfig.Photon {
  private final String name;
  private final Supplier<Transform3d> robotToCameraSupplier;
  private Double trustScale;
  private boolean enabled = true;

  private CameraConfig(String name, Transform3d robotToCamera) {
    Objects.requireNonNull(robotToCamera, "robotToCamera");
    this.name = validateName(name);
    this.robotToCameraSupplier = () -> robotToCamera;
  }

  private CameraConfig(String name, Supplier<Transform3d> robotToCameraSupplier) {
    this.name = validateName(name);
    this.robotToCameraSupplier =
        Objects.requireNonNull(robotToCameraSupplier, "robotToCameraSupplier");
    Objects.requireNonNull(
        robotToCameraSupplier.get(), "robotToCameraSupplier returned null initial transform");
  }

  private CameraConfig(CameraConfig other) {
    Objects.requireNonNull(other, "other");
    this.name = other.name;
    this.robotToCameraSupplier = other.robotToCameraSupplier;
    this.trustScale = other.trustScale;
    this.enabled = other.enabled;
  }

  /**
   * Creates a Limelight camera configuration with a fixed robot-to-camera transform.
   *
   * @param name coprocessor camera name
   * @param robotToCamera transform from robot center to camera mount
   * @return typed Limelight camera configuration
   */
  public static Limelight limelight(String name, Transform3d robotToCamera) {
    return new Limelight(name, robotToCamera);
  }

  /**
   * Creates a Limelight camera configuration with a dynamic robot-to-camera transform.
   *
   * @param name coprocessor camera name
   * @param robotToCameraSupplier supplier returning the current robot-to-camera transform
   * @return typed Limelight camera configuration
   */
  public static Limelight limelight(String name, Supplier<Transform3d> robotToCameraSupplier) {
    return new Limelight(name, robotToCameraSupplier);
  }

  /**
   * Creates a PhotonVision camera configuration with a fixed robot-to-camera transform.
   *
   * @param name coprocessor camera name
   * @param robotToCamera transform from robot center to camera mount
   * @return typed PhotonVision camera configuration
   */
  public static Photon photon(String name, Transform3d robotToCamera) {
    return new Photon(name, robotToCamera);
  }

  /**
   * Creates a PhotonVision camera configuration with a dynamic robot-to-camera transform.
   *
   * @param name coprocessor camera name
   * @param robotToCameraSupplier supplier returning the current robot-to-camera transform
   * @return typed PhotonVision camera configuration
   */
  public static Photon photon(String name, Supplier<Transform3d> robotToCameraSupplier) {
    return new Photon(name, robotToCameraSupplier);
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
   * Returns an independent copy of this configuration.
   *
   * @return copied camera configuration
   */
  public abstract CameraConfig copy();

  /**
   * Sets the per-camera trust multiplier override.
   *
   * @param trustScale positive trust multiplier
   */
  protected void setTrustScale(double trustScale) {
    this.trustScale = trustScale;
  }

  /**
   * Sets whether this camera starts enabled.
   *
   * @param enabled initial enabled state
   */
  protected void setEnabled(boolean enabled) {
    this.enabled = enabled;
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
   * Returns the robot-to-camera transform supplier.
   *
   * @return transform supplier
   */
  public Supplier<Transform3d> getRobotToCameraSupplier() {
    return robotToCameraSupplier;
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

  /** Typed configuration for a Limelight AprilTag camera. */
  public static final class Limelight extends CameraConfig {
    private LimelightMode mode;
    private LimelightModel model;
    private Double imuAssistAlpha;
    private Double yawCorrectionThresholdDegrees;
    private Integer yawCorrectionMinTags;
    private Integer yawCorrectionMinStreak;
    private Double yawCorrectionMaxSpeedMetersPerSecond;

    private Limelight(String name, Transform3d robotToCamera) {
      super(name, robotToCamera);
    }

    private Limelight(String name, Supplier<Transform3d> robotToCameraSupplier) {
      super(name, robotToCameraSupplier);
    }

    private Limelight(Limelight other) {
      super(other);
      this.mode = other.mode;
      this.model = other.model;
      this.imuAssistAlpha = other.imuAssistAlpha;
      this.yawCorrectionThresholdDegrees = other.yawCorrectionThresholdDegrees;
      this.yawCorrectionMinTags = other.yawCorrectionMinTags;
      this.yawCorrectionMinStreak = other.yawCorrectionMinStreak;
      this.yawCorrectionMaxSpeedMetersPerSecond = other.yawCorrectionMaxSpeedMetersPerSecond;
    }

    @Override
    public Limelight copy() {
      return new Limelight(this);
    }

    /**
     * Overrides the Limelight botpose mode ({@link LimelightMode#MEGA_TAG_1} or {@code 2}).
     *
     * @param mode Limelight pose mode
     * @return this configuration for chaining
     */
    public Limelight withMode(LimelightMode mode) {
      this.mode = mode;
      return this;
    }

    /**
     * Specifies the Limelight hardware model so MegaTag2 cross-range uncertainty reflects its yaw
     * latency while turning.
     *
     * @param model Limelight hardware model
     * @return this configuration for chaining
     */
    public Limelight withModel(LimelightModel model) {
      this.model = model;
      return this;
    }

    /**
     * Overrides the Limelight Mode 4 IMU assist complementary filter alpha (e.g. {@code 0.005}).
     *
     * @param alpha complementary filter alpha
     * @return this configuration for chaining
     */
    public Limelight withImuAssistAlpha(double alpha) {
      this.imuAssistAlpha = alpha;
      return this;
    }

    /**
     * Overrides the MegaTag1 yaw watchdog disagreement threshold, in degrees.
     *
     * @param thresholdDegrees disagreement threshold in degrees
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionThresholdDegrees(double thresholdDegrees) {
      this.yawCorrectionThresholdDegrees = thresholdDegrees;
      return this;
    }

    /**
     * Overrides the minimum visible tags required by the MegaTag1 yaw watchdog.
     *
     * @param minTags minimum visible tags
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMinTags(int minTags) {
      this.yawCorrectionMinTags = minTags;
      return this;
    }

    /**
     * Overrides the consecutive disagreeing frames required before the yaw watchdog snaps.
     *
     * @param minStreak consecutive frame count
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMinStreak(int minStreak) {
      this.yawCorrectionMinStreak = minStreak;
      return this;
    }

    /**
     * Overrides the maximum chassis translation speed under which the yaw watchdog may act.
     *
     * @param maxSpeedMetersPerSecond maximum speed in m/s
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMaxSpeedMetersPerSecond(double maxSpeedMetersPerSecond) {
      this.yawCorrectionMaxSpeedMetersPerSecond = maxSpeedMetersPerSecond;
      return this;
    }

    /**
     * Overrides the initial trust multiplier ({@code 1.0} = nominal).
     *
     * @param trustScale positive trust multiplier
     * @return this configuration for chaining
     */
    public Limelight withTrustScale(double trustScale) {
      setTrustScale(trustScale);
      return this;
    }

    /**
     * Sets whether this camera starts enabled.
     *
     * @param enabled initial enabled state
     * @return this configuration for chaining
     */
    public Limelight withEnabled(boolean enabled) {
      setEnabled(enabled);
      return this;
    }

    /**
     * Returns the Limelight mode override, or {@code null} if inheriting defaults.
     *
     * @return Limelight mode override, or {@code null}
     */
    public LimelightMode getMode() {
      return mode;
    }

    /**
     * Returns the Limelight hardware model override, or {@code null} if inheriting defaults.
     *
     * @return Limelight model override, or {@code null}
     */
    public LimelightModel getModel() {
      return model;
    }

    /**
     * Returns the IMU assist alpha override, or {@code null} if inheriting defaults.
     *
     * @return IMU assist alpha override, or {@code null}
     */
    public Double getImuAssistAlpha() {
      return imuAssistAlpha;
    }

    /**
     * Returns the yaw watchdog threshold override in degrees, or {@code null}.
     *
     * @return yaw watchdog threshold override, or {@code null}
     */
    public Double getYawCorrectionThresholdDegrees() {
      return yawCorrectionThresholdDegrees;
    }

    /**
     * Returns the yaw watchdog minimum tag count override, or {@code null}.
     *
     * @return minimum tag count override, or {@code null}
     */
    public Integer getYawCorrectionMinTags() {
      return yawCorrectionMinTags;
    }

    /**
     * Returns the yaw watchdog streak override, or {@code null}.
     *
     * @return streak override, or {@code null}
     */
    public Integer getYawCorrectionMinStreak() {
      return yawCorrectionMinStreak;
    }

    /**
     * Returns the yaw watchdog max speed override in {@code m/s}, or {@code null}.
     *
     * @return max speed override, or {@code null}
     */
    public Double getYawCorrectionMaxSpeedMetersPerSecond() {
      return yawCorrectionMaxSpeedMetersPerSecond;
    }
  }

  /** Typed configuration for a PhotonVision AprilTag camera. */
  public static final class Photon extends CameraConfig {
    private SingleTagStrategy singleTagStrategy;

    private Photon(String name, Transform3d robotToCamera) {
      super(name, robotToCamera);
    }

    private Photon(String name, Supplier<Transform3d> robotToCameraSupplier) {
      super(name, robotToCameraSupplier);
    }

    private Photon(Photon other) {
      super(other);
      this.singleTagStrategy = other.singleTagStrategy;
    }

    @Override
    public Photon copy() {
      return new Photon(this);
    }

    /**
     * Overrides the PhotonVision single-tag fallback strategy for this camera.
     *
     * @param strategy single-tag strategy
     * @return this configuration for chaining
     */
    public Photon withSingleTagStrategy(SingleTagStrategy strategy) {
      this.singleTagStrategy = strategy;
      return this;
    }

    /**
     * Overrides the initial trust multiplier ({@code 1.0} = nominal).
     *
     * @param trustScale positive trust multiplier
     * @return this configuration for chaining
     */
    public Photon withTrustScale(double trustScale) {
      setTrustScale(trustScale);
      return this;
    }

    /**
     * Sets whether this camera starts enabled.
     *
     * @param enabled initial enabled state
     * @return this configuration for chaining
     */
    public Photon withEnabled(boolean enabled) {
      setEnabled(enabled);
      return this;
    }

    /**
     * Returns the PhotonVision single-tag strategy override, or {@code null}.
     *
     * @return single-tag strategy override, or {@code null}
     */
    public SingleTagStrategy getSingleTagStrategy() {
      return singleTagStrategy;
    }
  }
}
