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

  /** Constructs a base camera config with a fixed robot-to-camera transform. */
  private CameraConfig(String name, Transform3d robotToCamera) {
    Objects.requireNonNull(robotToCamera, "robotToCamera");
    this.name = validateName(name);
    this.robotToCameraSupplier = () -> robotToCamera;
  }

  /** Constructs a base camera config with a dynamically supplied robot-to-camera transform. */
  private CameraConfig(String name, Supplier<Transform3d> robotToCameraSupplier) {
    this.name = validateName(name);
    this.robotToCameraSupplier =
        Objects.requireNonNull(robotToCameraSupplier, "robotToCameraSupplier");
    Objects.requireNonNull(
        robotToCameraSupplier.get(), "robotToCameraSupplier returned null initial transform");
  }

  /** Copy constructor shared by typed {@link Limelight} and {@link Photon} subclasses. */
  private CameraConfig(CameraConfig other) {
    Objects.requireNonNull(other, "other");
    this.name = other.name;
    this.robotToCameraSupplier = other.robotToCameraSupplier;
    this.trustScale = other.trustScale;
    this.enabled = other.enabled;
  }

  /**
   * Creates a Limelight camera configuration with a fixed robot-to-camera transform. Use this for
   * chassis-mounted Limelight cameras whose position relative to the robot center does not move.
   *
   * @param name coprocessor NetworkTables name configured in the Limelight web UI
   * @param robotToCamera fixed 3D transform from robot center (+X forward, +Y left, +Z up) to the
   *     camera lens
   * @return typed Limelight camera configuration ready for chaining optional overrides
   */
  public static Limelight limelight(String name, Transform3d robotToCamera) {
    return new Limelight(name, robotToCamera);
  }

  /**
   * Creates a Limelight camera configuration with a dynamic robot-to-camera transform. Use this
   * when the Limelight is mounted on a moving mechanism such as a turret, elevator, or pivoting
   * hood so its live 3D transform is queried every loop.
   *
   * @param name coprocessor NetworkTables name configured in the Limelight web UI
   * @param robotToCameraSupplier supplier returning the current robot-to-camera transform each tick
   * @return typed Limelight camera configuration ready for chaining optional overrides
   */
  public static Limelight limelight(String name, Supplier<Transform3d> robotToCameraSupplier) {
    return new Limelight(name, robotToCameraSupplier);
  }

  /**
   * Creates a PhotonVision camera configuration with a fixed robot-to-camera transform. Use this
   * for rigidly mounted PhotonVision AprilTag cameras on the chassis or superstructure.
   *
   * @param name camera name configured in the PhotonVision UI
   * @param robotToCamera fixed 3D transform from robot center (+X forward, +Y left, +Z up) to the
   *     camera lens
   * @return typed PhotonVision camera configuration ready for chaining optional overrides
   */
  public static Photon photon(String name, Transform3d robotToCamera) {
    return new Photon(name, robotToCamera);
  }

  /**
   * Creates a PhotonVision camera configuration with a dynamic robot-to-camera transform. Use this
   * when a PhotonVision camera rides on a turret, elevator, or arm whose pose changes during the
   * match.
   *
   * @param name camera name configured in the PhotonVision UI
   * @param robotToCameraSupplier supplier returning the current robot-to-camera transform each tick
   * @return typed PhotonVision camera configuration ready for chaining optional overrides
   */
  public static Photon photon(String name, Supplier<Transform3d> robotToCameraSupplier) {
    return new Photon(name, robotToCameraSupplier);
  }

  /** Trims and validates that a camera name is non-null and non-blank. */
  private static String validateName(String name) {
    Objects.requireNonNull(name, "name");
    String trimmed = name.trim();
    if (trimmed.isEmpty()) {
      throw new IllegalArgumentException("Camera name must not be blank");
    }
    return trimmed;
  }

  /**
   * Returns an independent copy of this configuration. Used internally by {@link OverVision} to
   * snapshot camera configs at startup so later edits to the caller's object have no side effects.
   *
   * @return copied camera configuration
   */
  public abstract CameraConfig copy();

  /**
   * Sets the per-camera trust multiplier override; subclasses expose fluent {@code
   * withTrustScale(double)} methods to callers.
   *
   * @param trustScale positive trust multiplier
   */
  protected void setTrustScale(double trustScale) {
    this.trustScale = trustScale;
  }

  /**
   * Sets whether this camera starts enabled; subclasses expose fluent {@code withEnabled(boolean)}
   * methods to callers.
   *
   * @param enabled initial enabled state
   */
  protected void setEnabled(boolean enabled) {
    this.enabled = enabled;
  }

  /**
   * Returns the coprocessor camera name used for NetworkTables lookup and telemetry paths.
   *
   * @return camera name
   */
  public String getName() {
    return name;
  }

  /**
   * Returns the supplier providing this camera's current robot-to-camera transform.
   *
   * @return transform supplier
   */
  public Supplier<Transform3d> getRobotToCameraSupplier() {
    return robotToCameraSupplier;
  }

  /**
   * Returns the per-camera trust scale override, or {@code null} if inheriting {@link
   * OverVision.Defaults#trustScale}.
   *
   * @return trust scale override, or {@code null}
   */
  public Double getTrustScale() {
    return trustScale;
  }

  /**
   * Returns whether this camera is configured to start enabled when {@link OverVision} initializes.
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
    private Integer blueAlliancePipeline;
    private Integer redAlliancePipeline;

    /** Constructs a Limelight config with a fixed robot-to-camera transform. */
    private Limelight(String name, Transform3d robotToCamera) {
      super(name, robotToCamera);
    }

    /** Constructs a Limelight config with a dynamic robot-to-camera transform supplier. */
    private Limelight(String name, Supplier<Transform3d> robotToCameraSupplier) {
      super(name, robotToCameraSupplier);
    }

    /** Copy constructor duplicating all Limelight overrides. */
    private Limelight(Limelight other) {
      super(other);
      this.mode = other.mode;
      this.model = other.model;
      this.imuAssistAlpha = other.imuAssistAlpha;
      this.yawCorrectionThresholdDegrees = other.yawCorrectionThresholdDegrees;
      this.yawCorrectionMinTags = other.yawCorrectionMinTags;
      this.yawCorrectionMinStreak = other.yawCorrectionMinStreak;
      this.yawCorrectionMaxSpeedMetersPerSecond = other.yawCorrectionMaxSpeedMetersPerSecond;
      this.blueAlliancePipeline = other.blueAlliancePipeline;
      this.redAlliancePipeline = other.redAlliancePipeline;
    }

    /**
     * Returns an independent copy of this Limelight configuration.
     *
     * @return copied Limelight configuration
     */
    @Override
    public Limelight copy() {
      return new Limelight(this);
    }

    /**
     * Overrides the Limelight pose pipeline mode ({@link LimelightMode#MEGA_TAG_1} or {@link
     * LimelightMode#MEGA_TAG_2}) for this camera. Use this if one specific camera should run
     * MegaTag1 while other cameras stay on MegaTag2.
     *
     * @param mode Limelight pose mode
     * @return this configuration for chaining
     */
    public Limelight withMode(LimelightMode mode) {
      this.mode = mode;
      return this;
    }

    /**
     * Specifies the Limelight hardware model ({@code LL3}, {@code LL3A}, {@code LL3G}, or {@code
     * LL4}) so MegaTag2 cross-range uncertainty reflects its real yaw latency while spinning. Set
     * this on every Limelight camera (especially Limelight 4) for optimal spin accuracy.
     *
     * @param model Limelight hardware model
     * @return this configuration for chaining
     */
    public Limelight withModel(LimelightModel model) {
      this.model = model;
      return this;
    }

    /**
     * Overrides the Limelight Mode 4 IMU assist complementary filter alpha (default {@code 0.005}).
     * Use this on a Limelight 4 if you need faster or slower convergence toward external yaw.
     *
     * @param alpha complementary filter alpha
     * @return this configuration for chaining
     */
    public Limelight withImuAssistAlpha(double alpha) {
      this.imuAssistAlpha = alpha;
      return this;
    }

    /**
     * Overrides the MegaTag1 yaw watchdog disagreement threshold in degrees for this camera. Raise
     * it if a long-range or low-resolution camera falsely snaps heading, or lower it for tighter
     * heading recovery.
     *
     * @param thresholdDegrees disagreement threshold in degrees
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionThresholdDegrees(double thresholdDegrees) {
      this.yawCorrectionThresholdDegrees = thresholdDegrees;
      return this;
    }

    /**
     * Overrides the minimum visible AprilTags required before this camera's MegaTag1 yaw watchdog
     * can reset chassis heading. Keep at 2 or higher to prevent single-tag ambiguity flips from
     * resetting gyro yaw.
     *
     * @param minTags minimum visible tags
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMinTags(int minTags) {
      this.yawCorrectionMinTags = minTags;
      return this;
    }

    /**
     * Overrides how many consecutive disagreeing MegaTag1 frames are required before this camera
     * triggers a heading reset. Raise this if transient motion blur causes occasional spikes.
     *
     * @param minStreak consecutive frame count
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMinStreak(int minStreak) {
      this.yawCorrectionMinStreak = minStreak;
      return this;
    }

    /**
     * Overrides the maximum chassis translation speed under which this camera's yaw watchdog is
     * allowed to correct heading. Keeping this low ensures yaw resets only happen when motion blur
     * and latency skew are minimal.
     *
     * @param maxSpeedMetersPerSecond maximum speed in m/s
     * @return this configuration for chaining
     */
    public Limelight withYawCorrectionMaxSpeedMetersPerSecond(double maxSpeedMetersPerSecond) {
      this.yawCorrectionMaxSpeedMetersPerSecond = maxSpeedMetersPerSecond;
      return this;
    }

    /**
     * Overrides this camera's initial trust multiplier ({@code 1.0} = nominal, {@code > 1.0} trusts
     * more, {@code < 1.0} trusts less). Use this when one camera has a shakier mount or lower
     * resolution than the rest.
     *
     * @param trustScale positive trust multiplier
     * @return this configuration for chaining
     */
    public Limelight withTrustScale(double trustScale) {
      setTrustScale(trustScale);
      return this;
    }

    /**
     * Sets whether this camera starts enabled at boot. Set to {@code false} if a camera is
     * temporarily disconnected or mounted for testing only and should be toggled on later.
     *
     * @param enabled initial enabled state
     * @return this configuration for chaining
     */
    public Limelight withEnabled(boolean enabled) {
      setEnabled(enabled);
      return this;
    }

    /**
     * Configures automatic alliance-based Limelight pipeline switching so robot code never has to
     * call {@code LimelightHelpers.setPipelineIndex(...)} directly. Pass the pipeline index tuned
     * for Blue alliance tags and the index tuned for Red alliance tags; {@link OverVision} updates
     * the camera automatically on startup and whenever Driver Station alliance changes.
     *
     * @param bluePipelineIndex Limelight pipeline index for Blue alliance ({@code >= 0})
     * @param redPipelineIndex Limelight pipeline index for Red alliance ({@code >= 0})
     * @return this configuration for chaining
     */
    public Limelight withAlliancePipelines(int bluePipelineIndex, int redPipelineIndex) {
      if (bluePipelineIndex < 0 || redPipelineIndex < 0) {
        throw new IllegalArgumentException("Pipeline indices must be >= 0");
      }
      this.blueAlliancePipeline = bluePipelineIndex;
      this.redAlliancePipeline = redPipelineIndex;
      return this;
    }

    /**
     * Returns the configured Blue-alliance pipeline index, or {@code null} if unset.
     *
     * @return Blue pipeline index, or {@code null}
     */
    public Integer getBlueAlliancePipeline() {
      return blueAlliancePipeline;
    }

    /**
     * Returns the configured Red-alliance pipeline index, or {@code null} if unset.
     *
     * @return Red pipeline index, or {@code null}
     */
    public Integer getRedAlliancePipeline() {
      return redAlliancePipeline;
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

    /** Constructs a PhotonVision config with a fixed robot-to-camera transform. */
    private Photon(String name, Transform3d robotToCamera) {
      super(name, robotToCamera);
    }

    /** Constructs a PhotonVision config with a dynamic robot-to-camera transform supplier. */
    private Photon(String name, Supplier<Transform3d> robotToCameraSupplier) {
      super(name, robotToCameraSupplier);
    }

    /** Copy constructor duplicating all PhotonVision overrides. */
    private Photon(Photon other) {
      super(other);
      this.singleTagStrategy = other.singleTagStrategy;
    }

    /**
     * Returns an independent copy of this PhotonVision configuration.
     *
     * @return copied PhotonVision configuration
     */
    @Override
    public Photon copy() {
      return new Photon(this);
    }

    /**
     * Overrides the single-tag fallback strategy ({@link SingleTagStrategy#LOWEST_AMBIGUITY} or
     * {@link SingleTagStrategy#TRIG_SOLVE}) for this camera. Choose {@code TRIG_SOLVE} when a
     * camera frequently sees a single distant tag and your gyro heading is reliable.
     *
     * @param strategy single-tag strategy
     * @return this configuration for chaining
     */
    public Photon withSingleTagStrategy(SingleTagStrategy strategy) {
      this.singleTagStrategy = strategy;
      return this;
    }

    /**
     * Overrides this camera's initial trust multiplier ({@code 1.0} = nominal, {@code > 1.0} trusts
     * more, {@code < 1.0} trusts less). Use this to down-weight a less rigid or lower-res camera
     * relative to primary cameras.
     *
     * @param trustScale positive trust multiplier
     * @return this configuration for chaining
     */
    public Photon withTrustScale(double trustScale) {
      setTrustScale(trustScale);
      return this;
    }

    /**
     * Sets whether this camera starts enabled at boot. Set to {@code false} to keep a spare or test
     * camera disabled until needed.
     *
     * @param enabled initial enabled state
     * @return this configuration for chaining
     */
    public Photon withEnabled(boolean enabled) {
      setEnabled(enabled);
      return this;
    }

    /**
     * Returns the PhotonVision single-tag strategy override, or {@code null} if inheriting
     * defaults.
     *
     * @return single-tag strategy override, or {@code null}
     */
    public SingleTagStrategy getSingleTagStrategy() {
      return singleTagStrategy;
    }
  }
}
