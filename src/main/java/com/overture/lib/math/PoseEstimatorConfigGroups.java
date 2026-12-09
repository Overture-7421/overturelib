// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorParam.BoolParam;
import com.overture.lib.math.PoseEstimatorParam.DoubleParam;
import com.overture.lib.math.PoseEstimatorParam.IntParam;

/**
 * Cohesive immutable parameter views and fluent section builders for {@link
 * SlipAwarePoseEstimator.Config}.
 *
 * <p>All backing values, clamping bounds, and NetworkTables tunable paths are defined once in
 * {@link PoseEstimatorParam}.
 */
public final class PoseEstimatorConfigGroups {
  /** Utility holder class; not instantiable. */
  private PoseEstimatorConfigGroups() {}

  /**
   * Construction- and reset-time priors and history buffer length.
   *
   * @param historyWindowSeconds retained snapshot duration for vision replay, in seconds
   * @param initialPositionStdDevMeters initial 1-sigma X/Y prior on startup/reset, in meters
   * @param initialHeadingStdDevRadians initial 1-sigma heading prior on startup/reset, in radians
   * @param resetHeadingStdDevRadians 1-sigma heading prior on rotation-only reset, in radians
   * @param initialCameraOffsetStdDevMeters initial 1-sigma camera X/Y bias prior, in meters
   * @param initialCameraYawOffsetStdDevRadians initial 1-sigma camera yaw bias prior, in radians
   * @param initialCameraSlots initial preallocated per-camera bias slot count
   */
  public record InitSettings(
      double historyWindowSeconds,
      double initialPositionStdDevMeters,
      double initialHeadingStdDevRadians,
      double resetHeadingStdDevRadians,
      double initialCameraOffsetStdDevMeters,
      double initialCameraYawOffsetStdDevRadians,
      int initialCameraSlots) {}

  /**
   * Wheel and gyro odometry base process-noise settings.
   *
   * @param positionNoiseMeters base per-loop 1-sigma X/Y wheel noise, in meters
   * @param distanceNoise additional 1-sigma X/Y noise per meter driven
   * @param headingNoiseRadians base per-loop 1-sigma gyro noise, in radians
   * @param turnNoise additional 1-sigma gyro noise per radian turned
   */
  public record OdometrySettings(
      double positionNoiseMeters,
      double distanceNoise,
      double headingNoiseRadians,
      double turnNoise) {}

  /**
   * Chassis-tilt odometry de-weighting and disabled-mode noise-inflation settings.
   *
   * @param deweightStartDegrees tilt magnitude where planar de-weighting begins, in degrees
   * @param deweightMaxDegrees tilt magnitude where planar translation zeros out, in degrees
   * @param maxNoiseMultiplier maximum 1-sigma position noise multiplier at max tilt
   * @param disabledOdometryNoiseMultiplier 1-sigma odometry noise multiplier while disabled
   */
  public record TiltSettings(
      double deweightStartDegrees,
      double deweightMaxDegrees,
      double maxNoiseMultiplier,
      double disabledOdometryNoiseMultiplier) {}

  /**
   * Wheel-slip and collision detection thresholds and process-noise inflation gains.
   *
   * @param reactionThresholdMps2 IMU-minus-wheel residual threshold, in m/s^2
   * @param kinematicThresholdMps 4-module rigid-body mismatch threshold, in m/s
   * @param gyroOmegaThresholdRadPerSec wheel-vs-gyro angular rate mismatch threshold, in rad/s
   * @param alongGain directional covariance inflation multiplier along slip vector
   * @param filterSmoothing low-pass smoothing factor in {@code [0, 0.95]}
   * @param isotropicNoiseMeters isotropic 1-sigma X/Y noise per m/s^2 of slip excess
   * @param headingNoiseRadians 1-sigma heading noise per m/s^2 of slip excess
   */
  public record SlipSettings(
      double reactionThresholdMps2,
      double kinematicThresholdMps,
      double gyroOmegaThresholdRadPerSec,
      double alongGain,
      double filterSmoothing,
      double isotropicNoiseMeters,
      double headingNoiseRadians) {}

  /**
   * Optional integrated IMU velocity blending settings during severe wheel slip.
   *
   * @param enabled {@code true} to blend integrated accelerometer velocity during slip
   * @param thresholdMps2 residual threshold activating IMU blend, in m/s^2
   * @param wheelTrustFalloff decay rate of wheel weight above threshold
   * @param minWheelTrust minimum wheel velocity weight in {@code [0, 1]}
   * @param maxWheelTrust maximum wheel velocity weight once blending activates in {@code [0, 1]}
   */
  public record ImuBlendSettings(
      boolean enabled,
      double thresholdMps2,
      double wheelTrustFalloff,
      double minWheelTrust,
      double maxWheelTrust) {}

  /**
   * Anisotropic AprilTag vision measurement noise and range settings.
   *
   * @param trustScale global vision trust multiplier ({@code > 1} trusts vision more)
   * @param maxSingleTagDistanceMeters hard single-tag distance cutoff ({@code 0} disables), in m
   * @param minDistanceMeters minimum effective camera-to-tag distance floor, in meters
   * @param rangeNoiseBaseMeters base 1-sigma noise along camera line of sight, in meters
   * @param rangeNoisePerMeterSquared distance-squared coefficient along line of sight
   * @param crossNoiseBaseMeters base 1-sigma noise perpendicular to line of sight, in meters
   * @param crossNoisePerMeterSquared distance-squared coefficient perpendicular to line of sight
   * @param headingNoiseBaseRadians base 1-sigma multi-tag 3D heading noise, in radians
   * @param headingNoisePerMeterSquared distance-squared coefficient for 3D heading noise
   */
  public record VisionSettings(
      double trustScale,
      double maxSingleTagDistanceMeters,
      double minDistanceMeters,
      double rangeNoiseBaseMeters,
      double rangeNoisePerMeterSquared,
      double crossNoiseBaseMeters,
      double crossNoisePerMeterSquared,
      double headingNoiseBaseRadians,
      double headingNoisePerMeterSquared) {}

  /**
   * Vision outlier rejection gates and post-crash covariance recovery settings.
   *
   * @param maxMahalanobisSquared hard Mahalanobis-squared rejection threshold
   * @param softMahalanobisSquared Huber-like soft noise inflation threshold
   * @param softMahalanobisInflation linear slope of covariance inflation above soft threshold
   * @param positionGateMinMeters minimum Euclidean position gate floor, in meters
   * @param positionGateSigmas sigma multiplier in the Euclidean position gate
   * @param positionGateMarginMeters additive margin on the Euclidean position gate, in meters
   * @param recoveryConsecutiveRejects consecutive clean rejections triggering crash recovery
   * @param recoveryMaxAmbiguity maximum PnP ambiguity eligible for crash recovery
   */
  public record GateSettings(
      double maxMahalanobisSquared,
      double softMahalanobisSquared,
      double softMahalanobisInflation,
      double positionGateMinMeters,
      double positionGateSigmas,
      double positionGateMarginMeters,
      int recoveryConsecutiveRejects,
      double recoveryMaxAmbiguity) {}

  /**
   * Online per-camera mounting offset learning and clamping settings.
   *
   * @param learn {@code true} to update camera mounting offsets online
   * @param apply {@code true} to subtract learned mounting offsets from observations
   * @param learningGain damped Kalman update step gain in {@code [0, 1]}
   * @param maxOffsetMeters symmetric clamp on learned X/Y offset, in meters
   * @param maxYawOffsetRadians symmetric clamp on learned yaw offset, in radians
   * @param maxPositionVarianceMetersSquared maximum pose trace allowed while learning, in m^2
   * @param maxMahalanobisSquared maximum innovation allowed while learning
   * @param maxAmbiguity maximum PnP ambiguity allowed while learning
   * @param maxTurnRateRadPerSec maximum yaw rate allowed while learning, in rad/s
   */
  public record CameraOffsetSettings(
      boolean learn,
      boolean apply,
      double learningGain,
      double maxOffsetMeters,
      double maxYawOffsetRadians,
      double maxPositionVarianceMetersSquared,
      double maxMahalanobisSquared,
      double maxAmbiguity,
      double maxTurnRateRadPerSec) {}

  /** Builds an immutable {@link InitSettings} snapshot from backing arrays. */
  static InitSettings initOf(double[] d, int[] i) {
    return new InitSettings(
        d[DoubleParam.HISTORY_WINDOW_SECONDS.ordinal()],
        d[DoubleParam.INITIAL_POSITION_STD_DEV_M.ordinal()],
        d[DoubleParam.INITIAL_HEADING_STD_DEV_RAD.ordinal()],
        d[DoubleParam.RESET_HEADING_STD_DEV_RAD.ordinal()],
        d[DoubleParam.INITIAL_CAMERA_OFFSET_STD_DEV_M.ordinal()],
        d[DoubleParam.INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD.ordinal()],
        i[IntParam.INITIAL_CAMERA_SLOTS.ordinal()]);
  }

  /** Builds an immutable {@link OdometrySettings} snapshot from backing arrays. */
  static OdometrySettings odometryOf(double[] d) {
    return new OdometrySettings(
        d[DoubleParam.ODOMETRY_POSITION_NOISE_M.ordinal()],
        d[DoubleParam.ODOMETRY_DISTANCE_NOISE.ordinal()],
        d[DoubleParam.ODOMETRY_HEADING_NOISE_RAD.ordinal()],
        d[DoubleParam.ODOMETRY_TURN_NOISE.ordinal()]);
  }

  /** Builds an immutable {@link TiltSettings} snapshot from backing arrays. */
  static TiltSettings tiltOf(double[] d) {
    return new TiltSettings(
        d[DoubleParam.TILT_DEWEIGHT_START_DEG.ordinal()],
        d[DoubleParam.TILT_DEWEIGHT_MAX_DEG.ordinal()],
        d[DoubleParam.TILT_MAX_NOISE_MULTIPLIER.ordinal()],
        d[DoubleParam.DISABLED_ODOMETRY_NOISE_MULTIPLIER.ordinal()]);
  }

  /** Builds an immutable {@link SlipSettings} snapshot from backing arrays. */
  static SlipSettings slipOf(double[] d) {
    return new SlipSettings(
        d[DoubleParam.SLIP_REACTION_THRESHOLD_MPS2.ordinal()],
        d[DoubleParam.SLIP_KINEMATIC_THRESHOLD_MPS.ordinal()],
        d[DoubleParam.SLIP_GYRO_OMEGA_THRESHOLD_RPS.ordinal()],
        d[DoubleParam.SLIP_ALONG_GAIN.ordinal()],
        d[DoubleParam.SLIP_FILTER_SMOOTHING.ordinal()],
        d[DoubleParam.SLIP_ISOTROPIC_NOISE_M.ordinal()],
        d[DoubleParam.SLIP_HEADING_NOISE_RAD.ordinal()]);
  }

  /** Builds an immutable {@link ImuBlendSettings} snapshot from backing arrays. */
  static ImuBlendSettings imuBlendOf(double[] d, boolean[] b) {
    return new ImuBlendSettings(
        b[BoolParam.IMU_VELOCITY_BLEND_ENABLED.ordinal()],
        d[DoubleParam.IMU_BLEND_THRESHOLD_MPS2.ordinal()],
        d[DoubleParam.IMU_BLEND_WHEEL_TRUST_FALLOFF.ordinal()],
        d[DoubleParam.IMU_BLEND_MIN_WHEEL_TRUST.ordinal()],
        d[DoubleParam.IMU_BLEND_MAX_WHEEL_TRUST.ordinal()]);
  }

  /** Builds an immutable {@link VisionSettings} snapshot from backing arrays. */
  static VisionSettings visionOf(double[] d) {
    return new VisionSettings(
        d[DoubleParam.VISION_TRUST_SCALE.ordinal()],
        d[DoubleParam.MAX_SINGLE_TAG_DISTANCE_M.ordinal()],
        d[DoubleParam.VISION_MIN_DISTANCE_M.ordinal()],
        d[DoubleParam.VISION_RANGE_NOISE_BASE_M.ordinal()],
        d[DoubleParam.VISION_RANGE_NOISE_PER_M2.ordinal()],
        d[DoubleParam.VISION_CROSS_NOISE_BASE_M.ordinal()],
        d[DoubleParam.VISION_CROSS_NOISE_PER_M2.ordinal()],
        d[DoubleParam.VISION_HEADING_NOISE_BASE_RAD.ordinal()],
        d[DoubleParam.VISION_HEADING_NOISE_PER_M2.ordinal()]);
  }

  /** Builds an immutable {@link GateSettings} snapshot from backing arrays. */
  static GateSettings gatesOf(double[] d, int[] i) {
    return new GateSettings(
        d[DoubleParam.MAX_MAHALANOBIS_SQ.ordinal()],
        d[DoubleParam.SOFT_MAHALANOBIS_SQ.ordinal()],
        d[DoubleParam.SOFT_MAHALANOBIS_INFLATION.ordinal()],
        d[DoubleParam.POSITION_GATE_MIN_M.ordinal()],
        d[DoubleParam.POSITION_GATE_SIGMAS.ordinal()],
        d[DoubleParam.POSITION_GATE_MARGIN_M.ordinal()],
        i[IntParam.RECOVERY_CONSECUTIVE_REJECTS.ordinal()],
        d[DoubleParam.RECOVERY_MAX_AMBIGUITY.ordinal()]);
  }

  /** Builds an immutable {@link CameraOffsetSettings} snapshot from backing arrays. */
  static CameraOffsetSettings cameraOffsetsOf(double[] d, boolean[] b) {
    return new CameraOffsetSettings(
        b[BoolParam.LEARN_CAMERA_OFFSETS.ordinal()],
        b[BoolParam.APPLY_CAMERA_OFFSETS.ordinal()],
        d[DoubleParam.CAMERA_OFFSET_LEARNING_GAIN.ordinal()],
        d[DoubleParam.CAMERA_MAX_OFFSET_M.ordinal()],
        d[DoubleParam.CAMERA_MAX_YAW_OFFSET_RAD.ordinal()],
        d[DoubleParam.CAMERA_LEARN_MAX_POS_VAR_M2.ordinal()],
        d[DoubleParam.CAMERA_LEARN_MAX_MAHALANOBIS_SQ.ordinal()],
        d[DoubleParam.CAMERA_LEARN_MAX_AMBIGUITY.ordinal()],
        d[DoubleParam.CAMERA_LEARN_MAX_TURN_RATE_RPS.ordinal()]);
  }

  /** Fluent builder for {@link InitSettings}. */
  public static final class InitBuilder {
    private final double[] d;
    private final int[] i;

    /** Creates an init-settings builder mutating the owning config builder arrays. */
    InitBuilder(double[] d, int[] i) {
      this.d = d;
      this.i = i;
    }

    /**
     * Sets retained snapshot history duration, in seconds.
     *
     * @param v history duration in seconds
     * @return this builder
     */
    public InitBuilder historyWindowSeconds(double v) {
      d[DoubleParam.HISTORY_WINDOW_SECONDS.ordinal()] = v;
      return this;
    }

    /**
     * Sets initial 1-sigma X/Y prior std-dev, in meters.
     *
     * @param v initial X/Y std-dev in meters
     * @return this builder
     */
    public InitBuilder initialPositionStdDevMeters(double v) {
      d[DoubleParam.INITIAL_POSITION_STD_DEV_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets initial 1-sigma heading prior std-dev, in radians.
     *
     * @param v initial heading std-dev in radians
     * @return this builder
     */
    public InitBuilder initialHeadingStdDevRadians(double v) {
      d[DoubleParam.INITIAL_HEADING_STD_DEV_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets 1-sigma heading std-dev used on rotation-only resets, in radians.
     *
     * @param v reset heading std-dev in radians
     * @return this builder
     */
    public InitBuilder resetHeadingStdDevRadians(double v) {
      d[DoubleParam.RESET_HEADING_STD_DEV_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets initial 1-sigma camera X/Y mounting bias prior, in meters.
     *
     * @param v initial camera X/Y bias prior in meters
     * @return this builder
     */
    public InitBuilder initialCameraOffsetStdDevMeters(double v) {
      d[DoubleParam.INITIAL_CAMERA_OFFSET_STD_DEV_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets initial 1-sigma camera yaw mounting bias prior, in radians.
     *
     * @param v initial camera yaw bias prior in radians
     * @return this builder
     */
    public InitBuilder initialCameraYawOffsetStdDevRadians(double v) {
      d[DoubleParam.INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets preallocated per-camera bias slot count.
     *
     * @param v slot count in {@code [1, 64]}
     * @return this builder
     */
    public InitBuilder initialCameraSlots(int v) {
      i[IntParam.INITIAL_CAMERA_SLOTS.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link OdometrySettings}. */
  public static final class OdometryBuilder {
    private final double[] d;

    /** Creates an odometry-noise builder mutating the owning config builder array. */
    OdometryBuilder(double[] d) {
      this.d = d;
    }

    /**
     * Sets base per-loop 1-sigma X/Y wheel noise, in meters.
     *
     * @param v base position noise in meters
     * @return this builder
     */
    public OdometryBuilder positionNoiseMeters(double v) {
      d[DoubleParam.ODOMETRY_POSITION_NOISE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets additional 1-sigma X/Y noise per meter driven.
     *
     * @param v dimensionless noise fraction per meter
     * @return this builder
     */
    public OdometryBuilder distanceNoise(double v) {
      d[DoubleParam.ODOMETRY_DISTANCE_NOISE.ordinal()] = v;
      return this;
    }

    /**
     * Sets base per-loop 1-sigma gyro heading noise, in radians.
     *
     * @param v base heading noise in radians
     * @return this builder
     */
    public OdometryBuilder headingNoiseRadians(double v) {
      d[DoubleParam.ODOMETRY_HEADING_NOISE_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets additional 1-sigma gyro heading noise per radian turned.
     *
     * @param v dimensionless noise fraction per radian
     * @return this builder
     */
    public OdometryBuilder turnNoise(double v) {
      d[DoubleParam.ODOMETRY_TURN_NOISE.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link TiltSettings}. */
  public static final class TiltBuilder {
    private final double[] d;

    /** Creates a tilt/disabled noise builder mutating the owning config builder array. */
    TiltBuilder(double[] d) {
      this.d = d;
    }

    /**
     * Sets combined tilt magnitude where planar de-weighting starts, in degrees.
     *
     * @param v start tilt angle in degrees
     * @return this builder
     */
    public TiltBuilder deweightStartDegrees(double v) {
      d[DoubleParam.TILT_DEWEIGHT_START_DEG.ordinal()] = v;
      return this;
    }

    /**
     * Sets combined tilt magnitude where planar wheel translation zeros out, in degrees.
     *
     * @param v maximum tilt angle in degrees
     * @return this builder
     */
    public TiltBuilder deweightMaxDegrees(double v) {
      d[DoubleParam.TILT_DEWEIGHT_MAX_DEG.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum 1-sigma position noise multiplier at full tilt.
     *
     * @param v noise multiplier {@code >= 1.0}
     * @return this builder
     */
    public TiltBuilder maxNoiseMultiplier(double v) {
      d[DoubleParam.TILT_MAX_NOISE_MULTIPLIER.ordinal()] = v;
      return this;
    }

    /**
     * Sets 1-sigma odometry noise multiplier applied while disabled.
     *
     * @param v disabled noise multiplier {@code >= 1.0}
     * @return this builder
     */
    public TiltBuilder disabledOdometryNoiseMultiplier(double v) {
      d[DoubleParam.DISABLED_ODOMETRY_NOISE_MULTIPLIER.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link SlipSettings}. */
  public static final class SlipBuilder {
    private final double[] d;

    /** Creates a slip-detection builder mutating the owning config builder array. */
    SlipBuilder(double[] d) {
      this.d = d;
    }

    /**
     * Sets IMU-minus-wheel residual threshold, in m/s^2.
     *
     * @param v reaction threshold in m/s^2
     * @return this builder
     */
    public SlipBuilder reactionThresholdMps2(double v) {
      d[DoubleParam.SLIP_REACTION_THRESHOLD_MPS2.ordinal()] = v;
      return this;
    }

    /**
     * Sets 4-module rigid-body kinematic mismatch threshold, in m/s.
     *
     * @param v kinematic slip threshold in m/s
     * @return this builder
     */
    public SlipBuilder kinematicThresholdMps(double v) {
      d[DoubleParam.SLIP_KINEMATIC_THRESHOLD_MPS.ordinal()] = v;
      return this;
    }

    /**
     * Sets wheel-vs-gyro angular velocity mismatch threshold, in rad/s.
     *
     * @param v angular rate slip threshold in rad/s
     * @return this builder
     */
    public SlipBuilder gyroOmegaThresholdRadPerSec(double v) {
      d[DoubleParam.SLIP_GYRO_OMEGA_THRESHOLD_RPS.ordinal()] = v;
      return this;
    }

    /**
     * Sets directional covariance inflation gain along the slip vector.
     *
     * @param v along-slip gain multiplier
     * @return this builder
     */
    public SlipBuilder alongGain(double v) {
      d[DoubleParam.SLIP_ALONG_GAIN.ordinal()] = v;
      return this;
    }

    /**
     * Sets low-pass smoothing factor on slip residuals in {@code [0, 0.95]}.
     *
     * @param v low-pass smoothing alpha
     * @return this builder
     */
    public SlipBuilder filterSmoothing(double v) {
      d[DoubleParam.SLIP_FILTER_SMOOTHING.ordinal()] = v;
      return this;
    }

    /**
     * Sets isotropic 1-sigma X/Y noise added per m/s^2 of slip excess.
     *
     * @param v isotropic noise gain in m / (m/s^2)
     * @return this builder
     */
    public SlipBuilder isotropicNoiseMeters(double v) {
      d[DoubleParam.SLIP_ISOTROPIC_NOISE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets 1-sigma heading noise added per m/s^2 of slip excess.
     *
     * @param v heading noise gain in rad / (m/s^2)
     * @return this builder
     */
    public SlipBuilder headingNoiseRadians(double v) {
      d[DoubleParam.SLIP_HEADING_NOISE_RAD.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link ImuBlendSettings}. */
  public static final class ImuBlendBuilder {
    private final double[] d;
    private final boolean[] b;

    /** Creates an IMU velocity blend builder mutating the owning config builder arrays. */
    ImuBlendBuilder(double[] d, boolean[] b) {
      this.d = d;
      this.b = b;
    }

    /**
     * Enables or disables integrated accelerometer velocity blending during severe slip.
     *
     * @param v {@code true} to enable IMU velocity blending
     * @return this builder
     */
    public ImuBlendBuilder enabled(boolean v) {
      b[BoolParam.IMU_VELOCITY_BLEND_ENABLED.ordinal()] = v;
      return this;
    }

    /**
     * Sets residual threshold activating IMU velocity blending, in m/s^2.
     *
     * @param v activation threshold in m/s^2
     * @return this builder
     */
    public ImuBlendBuilder thresholdMps2(double v) {
      d[DoubleParam.IMU_BLEND_THRESHOLD_MPS2.ordinal()] = v;
      return this;
    }

    /**
     * Sets wheel velocity weight decay rate above the blend threshold.
     *
     * @param v decay rate
     * @return this builder
     */
    public ImuBlendBuilder wheelTrustFalloff(double v) {
      d[DoubleParam.IMU_BLEND_WHEEL_TRUST_FALLOFF.ordinal()] = v;
      return this;
    }

    /**
     * Sets minimum wheel velocity weight during severe slip in {@code [0, 1]}.
     *
     * @param v minimum wheel trust weight
     * @return this builder
     */
    public ImuBlendBuilder minWheelTrust(double v) {
      d[DoubleParam.IMU_BLEND_MIN_WHEEL_TRUST.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum wheel velocity weight once blending activates in {@code [0, 1]}.
     *
     * @param v maximum wheel trust weight
     * @return this builder
     */
    public ImuBlendBuilder maxWheelTrust(double v) {
      d[DoubleParam.IMU_BLEND_MAX_WHEEL_TRUST.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link VisionSettings}. */
  public static final class VisionBuilder {
    private final double[] d;

    /** Creates a vision-noise builder mutating the owning config builder array. */
    VisionBuilder(double[] d) {
      this.d = d;
    }

    /**
     * Sets global vision trust scale ({@code > 1} trusts vision more).
     *
     * @param v global trust multiplier
     * @return this builder
     */
    public VisionBuilder trustScale(double v) {
      d[DoubleParam.VISION_TRUST_SCALE.ordinal()] = v;
      return this;
    }

    /**
     * Sets hard single-tag distance cutoff ({@code 0} disables), in meters.
     *
     * @param v max single-tag distance in meters
     * @return this builder
     */
    public VisionBuilder maxSingleTagDistanceMeters(double v) {
      d[DoubleParam.MAX_SINGLE_TAG_DISTANCE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets minimum effective tag distance floor for noise calculations, in meters.
     *
     * @param v minimum distance floor in meters
     * @return this builder
     */
    public VisionBuilder minDistanceMeters(double v) {
      d[DoubleParam.VISION_MIN_DISTANCE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets base 1-sigma noise along camera line of sight, in meters.
     *
     * @param v base range noise in meters
     * @return this builder
     */
    public VisionBuilder rangeNoiseBaseMeters(double v) {
      d[DoubleParam.VISION_RANGE_NOISE_BASE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets distance-squared coefficient for line-of-sight vision noise.
     *
     * @param v range noise per square meter
     * @return this builder
     */
    public VisionBuilder rangeNoisePerMeterSquared(double v) {
      d[DoubleParam.VISION_RANGE_NOISE_PER_M2.ordinal()] = v;
      return this;
    }

    /**
     * Sets base 1-sigma noise perpendicular to camera line of sight, in meters.
     *
     * @param v base cross-range noise in meters
     * @return this builder
     */
    public VisionBuilder crossNoiseBaseMeters(double v) {
      d[DoubleParam.VISION_CROSS_NOISE_BASE_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets distance-squared coefficient for cross-range vision noise.
     *
     * @param v cross-range noise per square meter
     * @return this builder
     */
    public VisionBuilder crossNoisePerMeterSquared(double v) {
      d[DoubleParam.VISION_CROSS_NOISE_PER_M2.ordinal()] = v;
      return this;
    }

    /**
     * Sets base 1-sigma multi-tag 3D heading noise, in radians.
     *
     * @param v base heading noise in radians
     * @return this builder
     */
    public VisionBuilder headingNoiseBaseRadians(double v) {
      d[DoubleParam.VISION_HEADING_NOISE_BASE_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets distance-squared coefficient for multi-tag 3D heading noise.
     *
     * @param v heading noise per square meter
     * @return this builder
     */
    public VisionBuilder headingNoisePerMeterSquared(double v) {
      d[DoubleParam.VISION_HEADING_NOISE_PER_M2.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link GateSettings}. */
  public static final class GateBuilder {
    private final double[] d;
    private final int[] i;

    /** Creates an outlier-gate builder mutating the owning config builder arrays. */
    GateBuilder(double[] d, int[] i) {
      this.d = d;
      this.i = i;
    }

    /**
     * Sets hard Mahalanobis-squared rejection threshold.
     *
     * @param v max Mahalanobis-squared gate
     * @return this builder
     */
    public GateBuilder maxMahalanobisSquared(double v) {
      d[DoubleParam.MAX_MAHALANOBIS_SQ.ordinal()] = v;
      return this;
    }

    /**
     * Sets Huber-like soft Mahalanobis inflation threshold.
     *
     * @param v soft Mahalanobis-squared threshold
     * @return this builder
     */
    public GateBuilder softMahalanobisSquared(double v) {
      d[DoubleParam.SOFT_MAHALANOBIS_SQ.ordinal()] = v;
      return this;
    }

    /**
     * Sets linear covariance inflation slope above the soft Mahalanobis threshold.
     *
     * @param v soft inflation slope
     * @return this builder
     */
    public GateBuilder softMahalanobisInflation(double v) {
      d[DoubleParam.SOFT_MAHALANOBIS_INFLATION.ordinal()] = v;
      return this;
    }

    /**
     * Sets minimum Euclidean position gate floor, in meters.
     *
     * @param v minimum position gate in meters
     * @return this builder
     */
    public GateBuilder positionGateMinMeters(double v) {
      d[DoubleParam.POSITION_GATE_MIN_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets sigma multiplier in the Euclidean position gate.
     *
     * @param v sigma multiplier
     * @return this builder
     */
    public GateBuilder positionGateSigmas(double v) {
      d[DoubleParam.POSITION_GATE_SIGMAS.ordinal()] = v;
      return this;
    }

    /**
     * Sets additive margin on the Euclidean position gate, in meters.
     *
     * @param v position gate margin in meters
     * @return this builder
     */
    public GateBuilder positionGateMarginMeters(double v) {
      d[DoubleParam.POSITION_GATE_MARGIN_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets consecutive clean rejections required to trigger crash recovery.
     *
     * @param v consecutive rejection count in {@code [1, 10]}
     * @return this builder
     */
    public GateBuilder recoveryConsecutiveRejects(int v) {
      i[IntParam.RECOVERY_CONSECUTIVE_REJECTS.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum PnP ambiguity allowed for crash recovery.
     *
     * @param v max PnP ambiguity in {@code [0, 1]}
     * @return this builder
     */
    public GateBuilder recoveryMaxAmbiguity(double v) {
      d[DoubleParam.RECOVERY_MAX_AMBIGUITY.ordinal()] = v;
      return this;
    }
  }

  /** Fluent builder for {@link CameraOffsetSettings}. */
  public static final class CameraOffsetBuilder {
    private final double[] d;
    private final boolean[] b;

    /** Creates a camera-offset learning builder mutating the owning config builder arrays. */
    CameraOffsetBuilder(double[] d, boolean[] b) {
      this.d = d;
      this.b = b;
    }

    /**
     * Enables or disables online learning of per-camera mounting offsets.
     *
     * @param v {@code true} to learn offsets online
     * @return this builder
     */
    public CameraOffsetBuilder learn(boolean v) {
      b[BoolParam.LEARN_CAMERA_OFFSETS.ordinal()] = v;
      return this;
    }

    /**
     * Enables or disables subtracting learned offsets from incoming vision observations.
     *
     * @param v {@code true} to apply learned offsets
     * @return this builder
     */
    public CameraOffsetBuilder apply(boolean v) {
      b[BoolParam.APPLY_CAMERA_OFFSETS.ordinal()] = v;
      return this;
    }

    /**
     * Sets step-size damping gain on camera offset Kalman updates in {@code [0, 1]}.
     *
     * @param v learning damping gain
     * @return this builder
     */
    public CameraOffsetBuilder learningGain(double v) {
      d[DoubleParam.CAMERA_OFFSET_LEARNING_GAIN.ordinal()] = v;
      return this;
    }

    /**
     * Sets symmetric clamp on learned camera X/Y offsets, in meters.
     *
     * @param v max X/Y offset in meters
     * @return this builder
     */
    public CameraOffsetBuilder maxOffsetMeters(double v) {
      d[DoubleParam.CAMERA_MAX_OFFSET_M.ordinal()] = v;
      return this;
    }

    /**
     * Sets symmetric clamp on learned camera yaw offsets, in radians.
     *
     * @param v max yaw offset in radians
     * @return this builder
     */
    public CameraOffsetBuilder maxYawOffsetRadians(double v) {
      d[DoubleParam.CAMERA_MAX_YAW_OFFSET_RAD.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum robot position variance trace allowed while learning, in m^2.
     *
     * @param v max position variance trace in m^2
     * @return this builder
     */
    public CameraOffsetBuilder maxPositionVarianceMetersSquared(double v) {
      d[DoubleParam.CAMERA_LEARN_MAX_POS_VAR_M2.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum Mahalanobis-squared innovation allowed while learning.
     *
     * @param v max Mahalanobis-squared innovation
     * @return this builder
     */
    public CameraOffsetBuilder maxMahalanobisSquared(double v) {
      d[DoubleParam.CAMERA_LEARN_MAX_MAHALANOBIS_SQ.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum PnP ambiguity allowed while learning.
     *
     * @param v max PnP ambiguity in {@code [0, 1]}
     * @return this builder
     */
    public CameraOffsetBuilder maxAmbiguity(double v) {
      d[DoubleParam.CAMERA_LEARN_MAX_AMBIGUITY.ordinal()] = v;
      return this;
    }

    /**
     * Sets maximum robot yaw rate magnitude allowed while learning, in rad/s.
     *
     * @param v max robot yaw rate in rad/s
     * @return this builder
     */
    public CameraOffsetBuilder maxTurnRateRadPerSec(double v) {
      d[DoubleParam.CAMERA_LEARN_MAX_TURN_RATE_RPS.ordinal()] = v;
      return this;
    }
  }
}
