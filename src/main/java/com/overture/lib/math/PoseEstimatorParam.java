// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/**
 * Single source of truth for every {@link SlipAwarePoseEstimator.Config} parameter: its default
 * value, safe clamping range, cross-field invariants, and NetworkTables tunable path.
 *
 * <p>Programmatic configuration via {@link SlipAwarePoseEstimator.Config.Builder}, typed reads via
 * {@link SlipAwarePoseEstimator.Config#get}, defensive copying, range validation, and {@link
 * SlipAwarePoseEstimatorTunables} publishing all read these descriptors directly so defaults,
 * bounds, and dashboard keys can never drift apart.
 */
public final class PoseEstimatorParam {
  /** Utility class; not instantiable. */
  private PoseEstimatorParam() {}

  /** Every numeric {@code double} parameter in {@link SlipAwarePoseEstimator.Config}. */
  public enum DoubleParam {
    /** Retained snapshot history window for out-of-order vision replay, in seconds. */
    HISTORY_WINDOW_SECONDS(1.5, 0.1, 10.0, null, false),
    /** Initial 1-sigma X/Y position prior on construction or full reset, in meters. */
    INITIAL_POSITION_STD_DEV_M(0.02, 1e-4, 10.0, null, false),
    /** Initial 1-sigma heading prior on construction or full reset, in radians. */
    INITIAL_HEADING_STD_DEV_RAD(0.008, 1e-4, Math.PI, null, false),
    /** 1-sigma heading prior applied on rotation-only heading reset, in radians. */
    RESET_HEADING_STD_DEV_RAD(0.005, 1e-4, Math.PI, null, false),
    /** Initial 1-sigma per-camera X/Y mounting offset prior, in meters. */
    INITIAL_CAMERA_OFFSET_STD_DEV_M(0.04, 1e-4, 0.5, null, false),
    /** Initial 1-sigma per-camera yaw mounting offset prior, in radians. */
    INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD(0.035, 1e-4, 0.5, null, false),

    /** Base per-loop 1-sigma X/Y wheel odometry noise, in meters. */
    ODOMETRY_POSITION_NOISE_M(0.003, 0.0, 0.05, "Odometry/PositionNoise", false),
    /** Additional 1-sigma X/Y wheel odometry noise per meter driven. */
    ODOMETRY_DISTANCE_NOISE(0.022, 0.0, 0.2, "Odometry/DistanceNoise", false),
    /** Base per-loop 1-sigma gyro heading noise, in radians. */
    ODOMETRY_HEADING_NOISE_RAD(0.0004, 0.0, 0.02, "Odometry/HeadingNoise", true),
    /** Additional 1-sigma gyro heading noise per radian turned. */
    ODOMETRY_TURN_NOISE(0.004, 0.0, 0.1, "Odometry/TurnNoise", true),

    /** Tilt angle where planar odometry de-weighting begins, in degrees. */
    TILT_DEWEIGHT_START_DEG(4.0, 0.5, 20.0, "Odometry/TiltStartDeg", true),
    /** Tilt angle where planar translation de-weighting reaches zero, in degrees. */
    TILT_DEWEIGHT_MAX_DEG(25.0, 1.5, 60.0, "Odometry/TiltMaxDeg", true),
    /** Maximum 1-sigma position noise multiplier at full chassis tilt. */
    TILT_MAX_NOISE_MULTIPLIER(4.0, 1.0, 20.0, "Odometry/TiltNoiseMultiplier", true),
    /** 1-sigma wheel odometry noise multiplier applied while the robot is disabled. */
    DISABLED_ODOMETRY_NOISE_MULTIPLIER(5.0, 1.0, 25.0, "Odometry/DisabledNoiseMultiplier", true),

    /** IMU-minus-wheel acceleration residual threshold triggering slip detection, in m/s^2. */
    SLIP_REACTION_THRESHOLD_MPS2(5.5, 0.5, 15.0, "Slip/ReactionThreshold", false),
    /** Four-module rigid-body kinematic mismatch threshold, in m/s. */
    SLIP_KINEMATIC_THRESHOLD_MPS(0.45, 0.05, 5.0, "Slip/KinematicThreshold", true),
    /** Wheel-versus-gyro yaw-rate mismatch threshold, in rad/s. */
    SLIP_GYRO_OMEGA_THRESHOLD_RPS(0.75, 0.1, 10.0, "Slip/GyroOmegaThreshold", true),
    /** Directional covariance inflation multiplier along the detected slip vector. */
    SLIP_ALONG_GAIN(1.4, 0.0, 5.0, "Slip/AlongSlipGain", false),
    /** Low-pass smoothing factor on the slip residual filter, in {@code [0, 0.95]}. */
    SLIP_FILTER_SMOOTHING(0.72, 0.0, 0.95, "Slip/FilterSmoothing", true),
    /** Isotropic 1-sigma X/Y noise added per m/s^2 of slip excess, in meters. */
    SLIP_ISOTROPIC_NOISE_M(0.012, 0.0, 0.2, "Slip/IsotropicNoise", true),
    /** 1-sigma heading noise added per m/s^2 of slip excess, in radians. */
    SLIP_HEADING_NOISE_RAD(0.0015, 0.0, 0.05, "Slip/HeadingNoise", true),

    /** Slip residual threshold activating integrated IMU velocity blending, in m/s^2. */
    IMU_BLEND_THRESHOLD_MPS2(3.0, 0.5, 10.0, "ImuBlend/Threshold", true),
    /** Decay rate of wheel velocity trust above the IMU blend threshold. */
    IMU_BLEND_WHEEL_TRUST_FALLOFF(0.85, 0.0, 5.0, "ImuBlend/WheelTrustFalloff", true),
    /** Minimum wheel velocity trust weight during severe slip, in {@code [0, 1]}. */
    IMU_BLEND_MIN_WHEEL_TRUST(0.12, 0.0, 1.0, "ImuBlend/MinWheelTrust", true),
    /** Maximum wheel velocity trust weight once IMU blending activates, in {@code [0, 1]}. */
    IMU_BLEND_MAX_WHEEL_TRUST(0.90, 0.0, 1.0, "ImuBlend/MaxWheelTrust", true),

    /** Global vision trust multiplier ({@code > 1} trusts vision observations more). */
    VISION_TRUST_SCALE(1.0, 0.1, 10.0, "Vision/TrustScale", false),
    /** Hard single-tag distance cutoff in meters ({@code 0} disables cutoff). */
    MAX_SINGLE_TAG_DISTANCE_M(0.0, 0.0, 20.0, "Vision/MaxSingleTagDistance", false),
    /** Minimum effective camera-to-tag distance floor used for noise scaling, in meters. */
    VISION_MIN_DISTANCE_M(0.4, 0.1, 2.0, "Vision/MinDistance", true),
    /** Base 1-sigma vision noise along camera line of sight, in meters. */
    VISION_RANGE_NOISE_BASE_M(0.025, 0.0, 1.0, "Vision/RangeNoiseBase", true),
    /** Distance-squared vision noise coefficient along camera line of sight. */
    VISION_RANGE_NOISE_PER_M2(0.015, 0.0, 1.0, "Vision/RangeNoisePerM2", true),
    /** Base 1-sigma vision noise perpendicular to camera line of sight, in meters. */
    VISION_CROSS_NOISE_BASE_M(0.018, 0.0, 1.0, "Vision/CrossNoiseBase", true),
    /** Distance-squared vision noise coefficient perpendicular to camera line of sight. */
    VISION_CROSS_NOISE_PER_M2(0.009, 0.0, 1.0, "Vision/CrossNoisePerM2", true),
    /** Base 1-sigma multi-tag 3D heading noise, in radians. */
    VISION_HEADING_NOISE_BASE_RAD(0.08, 0.0, 1.0, "Vision/HeadingNoiseBase", true),
    /** Distance-squared coefficient for multi-tag 3D heading noise. */
    VISION_HEADING_NOISE_PER_M2(0.025, 0.0, 1.0, "Vision/HeadingNoisePerM2", true),

    /** Hard Mahalanobis-squared outlier rejection threshold. */
    MAX_MAHALANOBIS_SQ(22.0, 5.0, 100.0, "Gates/MaxMahalanobisSq", false),
    /** Huber-like soft Mahalanobis-squared noise inflation threshold. */
    SOFT_MAHALANOBIS_SQ(3.24, 1.0, 22.0, "Gates/SoftMahalanobisSq", true),
    /** Linear covariance inflation slope above the soft Mahalanobis threshold. */
    SOFT_MAHALANOBIS_INFLATION(0.85, 0.0, 5.0, "Gates/SoftInflation", true),
    /** Minimum Euclidean position gate floor, in meters. */
    POSITION_GATE_MIN_M(0.70, 0.1, 5.0, "Gates/PositionGateMin", false),
    /** Sigma multiplier applied in the Euclidean position gate. */
    POSITION_GATE_SIGMAS(4.5, 1.0, 10.0, "Gates/PositionGateSigmas", true),
    /** Additive margin added to the Euclidean position gate, in meters. */
    POSITION_GATE_MARGIN_M(0.35, 0.0, 2.0, "Gates/PositionGateMargin", true),
    /** Maximum PnP ambiguity eligible to trigger post-crash covariance recovery. */
    RECOVERY_MAX_AMBIGUITY(0.25, 0.0, 1.0, "Gates/RecoveryMaxAmbiguity", true),

    /** Damped Kalman update gain for online camera mounting offset learning, in {@code [0, 1]}. */
    CAMERA_OFFSET_LEARNING_GAIN(0.25, 0.0, 1.0, "CameraOffsets/LearningGain", true),
    /** Symmetric clamp on learned camera X/Y mounting offsets, in meters. */
    CAMERA_MAX_OFFSET_M(0.09, 0.0, 0.3, "CameraOffsets/MaxOffset", true),
    /** Symmetric clamp on learned camera yaw mounting offsets, in radians. */
    CAMERA_MAX_YAW_OFFSET_RAD(0.08, 0.0, 0.3, "CameraOffsets/MaxYawOffset", true),
    /** Maximum pose position variance trace allowed while learning camera offsets, in m^2. */
    CAMERA_LEARN_MAX_POS_VAR_M2(0.012, 0.001, 0.1, "CameraOffsets/MaxPositionVariance", true),
    /** Maximum Mahalanobis-squared innovation allowed while learning camera offsets. */
    CAMERA_LEARN_MAX_MAHALANOBIS_SQ(4.5, 0.5, 22.0, "CameraOffsets/MaxMahalanobisSq", true),
    /** Maximum PnP ambiguity allowed while learning camera offsets. */
    CAMERA_LEARN_MAX_AMBIGUITY(0.22, 0.0, 1.0, "CameraOffsets/MaxAmbiguity", true),
    /** Maximum chassis angular speed allowed while learning camera offsets, in rad/s. */
    CAMERA_LEARN_MAX_TURN_RATE_RPS(1.5, 0.1, 10.0, "CameraOffsets/MaxTurnRate", true);

    static final DoubleParam[] VALUES = values();

    final double defaultValue;
    final double min;
    final double max;
    final String ntKey;
    final boolean advanced;

    /** Defines one double parameter descriptor with bounds and optional tunable key. */
    DoubleParam(double defaultValue, double min, double max, String ntKey, boolean advanced) {
      this.defaultValue = defaultValue;
      this.min = min;
      this.max = max;
      this.ntKey = ntKey;
      this.advanced = advanced;
    }

    /**
     * Returns this parameter's simulation-tuned default value.
     *
     * @return default value
     */
    public double defaultValue() {
      return defaultValue;
    }

    /**
     * Returns the lower clamp bound for this parameter.
     *
     * @return minimum allowed value
     */
    public double min() {
      return min;
    }

    /**
     * Returns the upper clamp bound for this parameter.
     *
     * @return maximum allowed value
     */
    public double max() {
      return max;
    }

    /**
     * Returns the NetworkTables tunable path, or {@code null} for construction-only parameters.
     *
     * @return tunable key or {@code null}
     */
    public String ntKey() {
      return ntKey;
    }

    /**
     * Returns {@code true} when this tunable is published under the {@code Advanced/} subtable.
     *
     * @return {@code true} if advanced tunable
     */
    public boolean isAdvanced() {
      return advanced;
    }

    /**
     * Clamps {@code value} into {@code [min, max]}, falling back to {@code defaultValue} on NaN or
     * infinity.
     *
     * @param value candidate parameter value
     * @return clamped finite value
     */
    public double clamp(double value) {
      return Double.isFinite(value) ? MathUtil.clamp(value, min, max) : defaultValue;
    }
  }

  /** Every integer parameter in {@link SlipAwarePoseEstimator.Config}. */
  public enum IntParam {
    /** Initial preallocated per-camera mounting bias slot count. */
    INITIAL_CAMERA_SLOTS(8, 1, 64, null, false),
    /** Consecutive clean rejected observations required to trigger post-crash recovery. */
    RECOVERY_CONSECUTIVE_REJECTS(3, 1, 10, "Gates/RecoveryRejects", true);

    static final IntParam[] VALUES = values();

    final int defaultValue;
    final int min;
    final int max;
    final String ntKey;
    final boolean advanced;

    /** Defines one integer parameter descriptor with bounds and optional tunable key. */
    IntParam(int defaultValue, int min, int max, String ntKey, boolean advanced) {
      this.defaultValue = defaultValue;
      this.min = min;
      this.max = max;
      this.ntKey = ntKey;
      this.advanced = advanced;
    }

    /**
     * Returns this parameter's default value.
     *
     * @return default value
     */
    public int defaultValue() {
      return defaultValue;
    }

    /**
     * Returns the lower clamp bound for this parameter.
     *
     * @return minimum allowed value
     */
    public int min() {
      return min;
    }

    /**
     * Returns the upper clamp bound for this parameter.
     *
     * @return maximum allowed value
     */
    public int max() {
      return max;
    }

    /**
     * Returns the NetworkTables tunable path, or {@code null} for construction-only parameters.
     *
     * @return tunable key or {@code null}
     */
    public String ntKey() {
      return ntKey;
    }

    /**
     * Returns {@code true} when this tunable is published under the {@code Advanced/} subtable.
     *
     * @return {@code true} if advanced tunable
     */
    public boolean isAdvanced() {
      return advanced;
    }

    /**
     * Clamps {@code value} into {@code [min, max]}.
     *
     * @param value candidate parameter value
     * @return clamped value
     */
    public int clamp(int value) {
      return MathUtil.clamp(value, min, max);
    }
  }

  /** Every boolean parameter in {@link SlipAwarePoseEstimator.Config}. */
  public enum BoolParam {
    /** Enables blending integrated IMU velocity into odometry during severe wheel slip. */
    IMU_VELOCITY_BLEND_ENABLED(false, "ImuBlend/Enabled", false),
    /** Enables online Kalman learning of per-camera mounting offsets. */
    LEARN_CAMERA_OFFSETS(true, "CameraOffsets/Learn", false),
    /** Enables subtracting learned mounting offsets from incoming vision observations. */
    APPLY_CAMERA_OFFSETS(true, "CameraOffsets/Apply", false);

    static final BoolParam[] VALUES = values();

    final boolean defaultValue;
    final String ntKey;
    final boolean advanced;

    /** Defines one boolean parameter descriptor with default value and tunable key. */
    BoolParam(boolean defaultValue, String ntKey, boolean advanced) {
      this.defaultValue = defaultValue;
      this.ntKey = ntKey;
      this.advanced = advanced;
    }

    /**
     * Returns this parameter's default boolean value.
     *
     * @return default value
     */
    public boolean defaultValue() {
      return defaultValue;
    }

    /**
     * Returns the NetworkTables tunable path for this boolean parameter.
     *
     * @return tunable key
     */
    public String ntKey() {
      return ntKey;
    }

    /**
     * Returns {@code true} when this tunable is published under the {@code Advanced/} subtable.
     *
     * @return {@code true} if advanced tunable
     */
    public boolean isAdvanced() {
      return advanced;
    }
  }

  /** Returns a freshly populated array containing every {@link DoubleParam}'s default value. */
  static double[] defaultDoubles() {
    double[] values = new double[DoubleParam.VALUES.length];
    for (DoubleParam p : DoubleParam.VALUES) {
      values[p.ordinal()] = p.defaultValue;
    }
    return values;
  }

  /** Returns a freshly populated array containing every {@link IntParam}'s default value. */
  static int[] defaultInts() {
    int[] values = new int[IntParam.VALUES.length];
    for (IntParam p : IntParam.VALUES) {
      values[p.ordinal()] = p.defaultValue;
    }
    return values;
  }

  /** Returns a freshly populated array containing every {@link BoolParam}'s default value. */
  static boolean[] defaultBools() {
    boolean[] values = new boolean[BoolParam.VALUES.length];
    for (BoolParam p : BoolParam.VALUES) {
      values[p.ordinal()] = p.defaultValue;
    }
    return values;
  }

  /** Clamps every double and integer array entry and enforces cross-field invariants in place. */
  static void clampAll(double[] doubles, int[] ints) {
    for (DoubleParam p : DoubleParam.VALUES) {
      doubles[p.ordinal()] = p.clamp(doubles[p.ordinal()]);
    }
    for (IntParam p : IntParam.VALUES) {
      ints[p.ordinal()] = p.clamp(ints[p.ordinal()]);
    }
    enforceInvariants(doubles);
  }

  /**
   * Enforces cross-parameter invariants so live dashboard edits and programmatic builds obey the
   * same constraints (for example, {@code tiltDeweightMaxDegrees >= tiltDeweightStartDegrees + 1}).
   */
  static void enforceInvariants(double[] doubles) {
    int startIdx = DoubleParam.TILT_DEWEIGHT_START_DEG.ordinal();
    int maxIdx = DoubleParam.TILT_DEWEIGHT_MAX_DEG.ordinal();
    double minMaxDeg = doubles[startIdx] + 1.0;
    if (doubles[maxIdx] < minMaxDeg) {
      doubles[maxIdx] = Math.min(minMaxDeg, DoubleParam.TILT_DEWEIGHT_MAX_DEG.max);
    }
  }
}
