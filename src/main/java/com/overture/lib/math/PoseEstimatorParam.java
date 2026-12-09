// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/**
 * Package-private single source of truth for every {@link SlipAwarePoseEstimator.Config} parameter:
 * its default value, safe clamping range, cross-field invariants, and NetworkTables tunable path.
 *
 * <p>Defensive copying, range validation, and {@link SlipAwarePoseEstimatorTunables} publishing all
 * iterate these enums directly so copy clamping and dashboard clamping can never drift apart.
 */
final class PoseEstimatorParam {
  /** Utility class; not instantiable. */
  private PoseEstimatorParam() {}

  /** Every numeric {@code double} parameter in {@link SlipAwarePoseEstimator.Config}. */
  enum DoubleParam {
    // Construction / reset settings (not live-tunable)
    HISTORY_WINDOW_SECONDS(1.5, 0.1, 10.0, null, false),
    INITIAL_POSITION_STD_DEV_M(0.02, 1e-4, 10.0, null, false),
    INITIAL_HEADING_STD_DEV_RAD(0.008, 1e-4, Math.PI, null, false),
    RESET_HEADING_STD_DEV_RAD(0.005, 1e-4, Math.PI, null, false),
    INITIAL_CAMERA_OFFSET_STD_DEV_M(0.04, 1e-4, 0.5, null, false),
    INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD(0.035, 1e-4, 0.5, null, false),

    // Odometry process noise
    ODOMETRY_POSITION_NOISE_M(0.003, 0.0, 0.05, "Odometry/PositionNoise", false),
    ODOMETRY_DISTANCE_NOISE(0.022, 0.0, 0.2, "Odometry/DistanceNoise", false),
    ODOMETRY_HEADING_NOISE_RAD(0.0004, 0.0, 0.02, "Odometry/HeadingNoise", true),
    ODOMETRY_TURN_NOISE(0.004, 0.0, 0.1, "Odometry/TurnNoise", true),

    // Tilt de-weighting and disabled noise inflation
    TILT_DEWEIGHT_START_DEG(4.0, 0.5, 20.0, "Odometry/TiltStartDeg", true),
    TILT_DEWEIGHT_MAX_DEG(25.0, 1.5, 60.0, "Odometry/TiltMaxDeg", true),
    TILT_MAX_NOISE_MULTIPLIER(4.0, 1.0, 20.0, "Odometry/TiltNoiseMultiplier", true),
    DISABLED_ODOMETRY_NOISE_MULTIPLIER(5.0, 1.0, 25.0, "Odometry/DisabledNoiseMultiplier", true),

    // Slip detection
    SLIP_REACTION_THRESHOLD_MPS2(5.5, 0.5, 15.0, "Slip/ReactionThreshold", false),
    SLIP_KINEMATIC_THRESHOLD_MPS(0.45, 0.05, 5.0, "Slip/KinematicThreshold", true),
    SLIP_GYRO_OMEGA_THRESHOLD_RPS(0.75, 0.1, 10.0, "Slip/GyroOmegaThreshold", true),
    SLIP_ALONG_GAIN(1.4, 0.0, 5.0, "Slip/AlongSlipGain", false),
    SLIP_FILTER_SMOOTHING(0.72, 0.0, 0.95, "Slip/FilterSmoothing", true),
    SLIP_ISOTROPIC_NOISE_M(0.012, 0.0, 0.2, "Slip/IsotropicNoise", true),
    SLIP_HEADING_NOISE_RAD(0.0015, 0.0, 0.05, "Slip/HeadingNoise", true),

    // Optional IMU velocity blend
    IMU_BLEND_THRESHOLD_MPS2(3.0, 0.5, 10.0, "ImuBlend/Threshold", true),
    IMU_BLEND_WHEEL_TRUST_FALLOFF(0.85, 0.0, 5.0, "ImuBlend/WheelTrustFalloff", true),
    IMU_BLEND_MIN_WHEEL_TRUST(0.12, 0.0, 1.0, "ImuBlend/MinWheelTrust", true),
    IMU_BLEND_MAX_WHEEL_TRUST(0.90, 0.0, 1.0, "ImuBlend/MaxWheelTrust", true),

    // Vision noise
    VISION_TRUST_SCALE(1.0, 0.1, 10.0, "Vision/TrustScale", false),
    MAX_SINGLE_TAG_DISTANCE_M(0.0, 0.0, 20.0, "Vision/MaxSingleTagDistance", false),
    VISION_MIN_DISTANCE_M(0.4, 0.1, 2.0, "Vision/MinDistance", true),
    VISION_RANGE_NOISE_BASE_M(0.025, 0.0, 1.0, "Vision/RangeNoiseBase", true),
    VISION_RANGE_NOISE_PER_M2(0.015, 0.0, 1.0, "Vision/RangeNoisePerM2", true),
    VISION_CROSS_NOISE_BASE_M(0.018, 0.0, 1.0, "Vision/CrossNoiseBase", true),
    VISION_CROSS_NOISE_PER_M2(0.009, 0.0, 1.0, "Vision/CrossNoisePerM2", true),
    VISION_HEADING_NOISE_BASE_RAD(0.08, 0.0, 1.0, "Vision/HeadingNoiseBase", true),
    VISION_HEADING_NOISE_PER_M2(0.025, 0.0, 1.0, "Vision/HeadingNoisePerM2", true),

    // Outlier gates and recovery
    MAX_MAHALANOBIS_SQ(22.0, 5.0, 100.0, "Gates/MaxMahalanobisSq", false),
    SOFT_MAHALANOBIS_SQ(3.24, 1.0, 22.0, "Gates/SoftMahalanobisSq", true),
    SOFT_MAHALANOBIS_INFLATION(0.85, 0.0, 5.0, "Gates/SoftInflation", true),
    POSITION_GATE_MIN_M(0.70, 0.1, 5.0, "Gates/PositionGateMin", false),
    POSITION_GATE_SIGMAS(4.5, 1.0, 10.0, "Gates/PositionGateSigmas", true),
    POSITION_GATE_MARGIN_M(0.35, 0.0, 2.0, "Gates/PositionGateMargin", true),
    RECOVERY_MAX_AMBIGUITY(0.25, 0.0, 1.0, "Gates/RecoveryMaxAmbiguity", true),

    // Online camera mounting offset learning
    CAMERA_OFFSET_LEARNING_GAIN(0.25, 0.0, 1.0, "CameraOffsets/LearningGain", true),
    CAMERA_MAX_OFFSET_M(0.09, 0.0, 0.3, "CameraOffsets/MaxOffset", true),
    CAMERA_MAX_YAW_OFFSET_RAD(0.08, 0.0, 0.3, "CameraOffsets/MaxYawOffset", true),
    CAMERA_LEARN_MAX_POS_VAR_M2(0.012, 0.001, 0.1, "CameraOffsets/MaxPositionVariance", true),
    CAMERA_LEARN_MAX_MAHALANOBIS_SQ(4.5, 0.5, 22.0, "CameraOffsets/MaxMahalanobisSq", true),
    CAMERA_LEARN_MAX_AMBIGUITY(0.22, 0.0, 1.0, "CameraOffsets/MaxAmbiguity", true),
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

    /** Clamps {@code value} into {@code [min, max]}, falling back to {@code defaultValue}. */
    double clamp(double value) {
      return Double.isFinite(value) ? MathUtil.clamp(value, min, max) : defaultValue;
    }
  }

  /** Every integer parameter in {@link SlipAwarePoseEstimator.Config}. */
  enum IntParam {
    INITIAL_CAMERA_SLOTS(8, 1, 64, null, false),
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

    /** Clamps {@code value} into {@code [min, max]}. */
    int clamp(int value) {
      return MathUtil.clamp(value, min, max);
    }
  }

  /** Every boolean parameter in {@link SlipAwarePoseEstimator.Config}. */
  enum BoolParam {
    IMU_VELOCITY_BLEND_ENABLED(false, "ImuBlend/Enabled", false),
    LEARN_CAMERA_OFFSETS(true, "CameraOffsets/Learn", false),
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
