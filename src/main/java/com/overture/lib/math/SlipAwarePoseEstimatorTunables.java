// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableTable;
import edu.wpi.first.math.MathUtil;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Package-private dashboard tunable wiring for {@link SlipAwarePoseEstimator}.
 *
 * <p>Kept separate from the EKF math so mentors can read and adjust live {@code /Tunables} paths
 * and safe clamping bounds without wading through the filter implementation.
 */
final class SlipAwarePoseEstimatorTunables {
  private static final TunableConfig kSettingCfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
  private static final TunableConfig kReadOnlyCfg =
      TunableConfig.of(TunableOption.IMMUTABLE, TunableOption.ALWAYS_GET);
  private static final TunableConfig kActionCfg =
      TunableConfig.of(TunableOption.ROBUST, TunableOption.ALWAYS_GET);

  /** Utility class; not instantiable. */
  private SlipAwarePoseEstimatorTunables() {}

  /**
   * Binds all core, advanced, and read-only pose estimator dashboard entries under {@code table}.
   * Invoked by {@link SlipAwarePoseEstimator#publishTunable(TunableTable)}.
   *
   * @param estimator live pose estimator instance for actions and read-only diagnostics
   * @param config mutable estimator configuration bound to tunable entries
   * @param table destination tunable table
   */
  static void publish(
      SlipAwarePoseEstimator estimator, SlipAwarePoseEstimator.Config config, TunableTable table) {
    TunableTable adv = table.getTable("Advanced");
    publishOdometry(config, table, adv);
    publishTilt(config, adv);
    publishSlip(config, table, adv);
    publishImuBlend(config, table, adv);
    publishVisionCore(config, table, adv);
    publishVisionTranslationNoise(config, adv);
    publishVisionHeadingNoise(config, adv);
    publishMahalanobisGates(config, table, adv);
    publishPositionGates(config, table, adv);
    publishCameraFlags(estimator, config, table);
    publishCameraClamps(config, adv);
    publishCameraLimits(config, adv);
    publishReadOnlyState(estimator, table);
  }

  /** Publishes wheel and gyro odometry process-noise tunables. */
  private static void publishOdometry(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    publishClampedDouble(
        table,
        "Odometry/PositionNoise",
        () -> config.odometryPositionNoiseMeters,
        v -> config.odometryPositionNoiseMeters = v,
        0.0,
        0.05);
    publishClampedDouble(
        table,
        "Odometry/DistanceNoise",
        () -> config.odometryDistanceNoise,
        v -> config.odometryDistanceNoise = v,
        0.0,
        0.2);
    publishClampedDouble(
        adv,
        "Odometry/HeadingNoise",
        () -> config.odometryHeadingNoiseRadians,
        v -> config.odometryHeadingNoiseRadians = v,
        0.0,
        0.02);
    publishClampedDouble(
        adv,
        "Odometry/TurnNoise",
        () -> config.odometryTurnNoise,
        v -> config.odometryTurnNoise = v,
        0.0,
        0.1);
  }

  /** Publishes chassis-tilt odometry de-weighting and noise-inflation tunables. */
  private static void publishTilt(SlipAwarePoseEstimator.Config config, TunableTable adv) {
    publishClampedDouble(
        adv,
        "Odometry/TiltStartDeg",
        () -> config.tiltDeweightStartDegrees,
        v -> config.tiltDeweightStartDegrees = v,
        0.5,
        20.0);
    publishClampedDouble(
        adv,
        "Odometry/TiltMaxDeg",
        () -> config.tiltDeweightMaxDegrees,
        v -> config.tiltDeweightMaxDegrees = v,
        5.0,
        60.0);
    publishClampedDouble(
        adv,
        "Odometry/TiltNoiseMultiplier",
        () -> config.tiltMaxNoiseMultiplier,
        v -> config.tiltMaxNoiseMultiplier = v,
        1.0,
        20.0);
    publishClampedDouble(
        adv,
        "Odometry/DisabledNoiseMultiplier",
        () -> config.disabledOdometryNoiseMultiplier,
        v -> config.disabledOdometryNoiseMultiplier = v,
        1.0,
        25.0);
  }

  /** Publishes slip reaction threshold, smoothing, and process-noise inflation tunables. */
  private static void publishSlip(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    publishClampedDouble(
        table,
        "Slip/ReactionThreshold",
        () -> config.slipReactionThresholdMetersPerSecondSquared,
        v -> config.slipReactionThresholdMetersPerSecondSquared = v,
        0.5,
        10.0);
    publishClampedDouble(
        table,
        "Slip/AlongSlipGain",
        () -> config.slipAlongGain,
        v -> config.slipAlongGain = v,
        0.0,
        5.0);
    publishClampedDouble(
        adv,
        "Slip/FilterSmoothing",
        () -> config.slipFilterSmoothing,
        v -> config.slipFilterSmoothing = v,
        0.0,
        0.95);
    publishClampedDouble(
        adv,
        "Slip/IsotropicNoise",
        () -> config.slipIsotropicNoiseMeters,
        v -> config.slipIsotropicNoiseMeters = v,
        0.0,
        0.2);
    publishClampedDouble(
        adv,
        "Slip/HeadingNoise",
        () -> config.slipHeadingNoiseRadians,
        v -> config.slipHeadingNoiseRadians = v,
        0.0,
        0.05);
  }

  /** Publishes optional IMU velocity blending enable flag and trust-falloff tunables. */
  private static void publishImuBlend(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    table.publishBoolean(
        "ImuBlend/Enabled",
        () -> config.imuVelocityBlendEnabled,
        v -> config.imuVelocityBlendEnabled = v,
        kSettingCfg);
    publishClampedDouble(
        adv,
        "ImuBlend/Threshold",
        () -> config.imuBlendThresholdMetersPerSecondSquared,
        v -> config.imuBlendThresholdMetersPerSecondSquared = v,
        0.5,
        10.0);
    publishClampedDouble(
        adv,
        "ImuBlend/WheelTrustFalloff",
        () -> config.imuBlendWheelTrustFalloff,
        v -> config.imuBlendWheelTrustFalloff = v,
        0.0,
        5.0);
    publishClampedDouble(
        adv,
        "ImuBlend/MinWheelTrust",
        () -> config.imuBlendMinWheelTrust,
        v -> config.imuBlendMinWheelTrust = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "ImuBlend/MaxWheelTrust",
        () -> config.imuBlendMaxWheelTrust,
        v -> config.imuBlendMaxWheelTrust = v,
        0.0,
        1.0);
  }

  /** Publishes vision trust scale, single-tag range cutoff, and minimum distance tunables. */
  private static void publishVisionCore(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    publishClampedDouble(
        table,
        "Vision/TrustScale",
        () -> config.visionTrustScale,
        v -> config.visionTrustScale = v,
        0.1,
        10.0);
    publishClampedDouble(
        table,
        "Vision/MaxSingleTagDistance",
        () -> config.maxSingleTagDistanceMeters,
        v -> config.maxSingleTagDistanceMeters = v,
        0.0,
        20.0);
    publishClampedDouble(
        adv,
        "Vision/MinDistance",
        () -> config.visionMinDistanceMeters,
        v -> config.visionMinDistanceMeters = v,
        0.1,
        2.0);
  }

  /** Publishes anisotropic vision range and cross-range noise coefficients. */
  private static void publishVisionTranslationNoise(
      SlipAwarePoseEstimator.Config config, TunableTable adv) {
    publishClampedDouble(
        adv,
        "Vision/RangeNoiseBase",
        () -> config.visionRangeNoiseBaseMeters,
        v -> config.visionRangeNoiseBaseMeters = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "Vision/RangeNoisePerM2",
        () -> config.visionRangeNoisePerMeterSquared,
        v -> config.visionRangeNoisePerMeterSquared = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "Vision/CrossNoiseBase",
        () -> config.visionCrossNoiseBaseMeters,
        v -> config.visionCrossNoiseBaseMeters = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "Vision/CrossNoisePerM2",
        () -> config.visionCrossNoisePerMeterSquared,
        v -> config.visionCrossNoisePerMeterSquared = v,
        0.0,
        1.0);
  }

  /** Publishes vision heading noise coefficients for multi-tag 3D heading observations. */
  private static void publishVisionHeadingNoise(
      SlipAwarePoseEstimator.Config config, TunableTable adv) {
    publishClampedDouble(
        adv,
        "Vision/HeadingNoiseBase",
        () -> config.visionHeadingNoiseBaseRadians,
        v -> config.visionHeadingNoiseBaseRadians = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "Vision/HeadingNoisePerM2",
        () -> config.visionHeadingNoisePerMeterSquared,
        v -> config.visionHeadingNoisePerMeterSquared = v,
        0.0,
        1.0);
  }

  /** Publishes hard and soft Mahalanobis outlier gate tunables. */
  private static void publishMahalanobisGates(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    publishClampedDouble(
        table,
        "Gates/MaxMahalanobisSq",
        () -> config.maxMahalanobisSquared,
        v -> config.maxMahalanobisSquared = v,
        5.0,
        100.0);
    publishClampedDouble(
        adv,
        "Gates/SoftMahalanobisSq",
        () -> config.softMahalanobisSquared,
        v -> config.softMahalanobisSquared = v,
        1.0,
        22.0);
    publishClampedDouble(
        adv,
        "Gates/SoftInflation",
        () -> config.softMahalanobisInflation,
        v -> config.softMahalanobisInflation = v,
        0.0,
        5.0);
  }

  /** Publishes Euclidean position gate and post-crash recovery tunables. */
  private static void publishPositionGates(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    publishClampedDouble(
        table,
        "Gates/PositionGateMin",
        () -> config.positionGateMinMeters,
        v -> config.positionGateMinMeters = v,
        0.1,
        5.0);
    publishClampedDouble(
        adv,
        "Gates/PositionGateSigmas",
        () -> config.positionGateSigmas,
        v -> config.positionGateSigmas = v,
        1.0,
        10.0);
    publishClampedDouble(
        adv,
        "Gates/PositionGateMargin",
        () -> config.positionGateMarginMeters,
        v -> config.positionGateMarginMeters = v,
        0.0,
        2.0);
    adv.publishInt(
        "Gates/RecoveryRejects",
        () -> config.recoveryConsecutiveRejects,
        v -> config.recoveryConsecutiveRejects = MathUtil.clamp(v, 1, 10),
        kSettingCfg);
    publishClampedDouble(
        adv,
        "Gates/RecoveryMaxAmbiguity",
        () -> config.recoveryMaxAmbiguity,
        v -> config.recoveryMaxAmbiguity = v,
        0.0,
        1.0);
  }

  /** Publishes online camera mounting offset enable flags and reset action. */
  private static void publishCameraFlags(
      SlipAwarePoseEstimator estimator, SlipAwarePoseEstimator.Config config, TunableTable table) {
    table.publishBoolean(
        "CameraOffsets/Learn",
        () -> config.learnCameraOffsets,
        v -> config.learnCameraOffsets = v,
        kSettingCfg);
    table.publishBoolean(
        "CameraOffsets/Apply",
        () -> config.applyCameraOffsets,
        v -> config.applyCameraOffsets = v,
        kSettingCfg);
    table.publishBoolean(
        "CameraOffsets/Reset",
        () -> false,
        v -> {
          if (v) {
            estimator.resetLearnedCameraOffsets();
          }
        },
        kActionCfg);
  }

  /** Publishes online camera mounting offset learning gain and symmetric clamps. */
  private static void publishCameraClamps(SlipAwarePoseEstimator.Config config, TunableTable adv) {
    publishClampedDouble(
        adv,
        "CameraOffsets/LearningGain",
        () -> config.cameraOffsetLearningGain,
        v -> config.cameraOffsetLearningGain = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxOffset",
        () -> config.cameraMaxOffsetMeters,
        v -> config.cameraMaxOffsetMeters = v,
        0.0,
        0.3);
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxYawOffset",
        () -> config.cameraMaxYawOffsetRadians,
        v -> config.cameraMaxYawOffsetRadians = v,
        0.0,
        0.3);
  }

  /** Publishes gating thresholds controlling when online camera mounting bias may update. */
  private static void publishCameraLimits(SlipAwarePoseEstimator.Config config, TunableTable adv) {
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxPositionVariance",
        () -> config.cameraLearnMaxPositionVarianceMetersSquared,
        v -> config.cameraLearnMaxPositionVarianceMetersSquared = v,
        0.001,
        0.1);
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxMahalanobisSq",
        () -> config.cameraLearnMaxMahalanobisSquared,
        v -> config.cameraLearnMaxMahalanobisSquared = v,
        0.5,
        22.0);
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxAmbiguity",
        () -> config.cameraLearnMaxAmbiguity,
        v -> config.cameraLearnMaxAmbiguity = v,
        0.0,
        1.0);
    publishClampedDouble(
        adv,
        "CameraOffsets/MaxTurnRate",
        () -> config.cameraLearnMaxTurnRateRadiansPerSecond,
        v -> config.cameraLearnMaxTurnRateRadiansPerSecond = v,
        0.1,
        10.0);
  }

  /** Publishes read-only estimator uncertainty and slip diagnostics. */
  private static void publishReadOnlyState(SlipAwarePoseEstimator estimator, TunableTable table) {
    table.publishDouble(
        "State/SlipMagnitude",
        estimator::getSlipMagnitudeMetersPerSecondSquared,
        null,
        kReadOnlyCfg);
    table.publishBoolean("State/Slipping", estimator::isSlipping, null, kReadOnlyCfg);
    table.publishDouble(
        "State/PositionStdDev", estimator::getPositionStdDevMeters, null, kReadOnlyCfg);
    table.publishDouble(
        "State/HeadingStdDev", estimator::getHeadingStdDevRadians, null, kReadOnlyCfg);
  }

  /** Publishes one finite-clamped double setting on {@code table}. */
  private static void publishClampedDouble(
      TunableTable table,
      String key,
      DoubleSupplier getter,
      DoubleConsumer setter,
      double min,
      double max) {
    table.publishDouble(
        key,
        getter,
        v -> {
          if (Double.isFinite(v)) {
            setter.accept(MathUtil.clamp(v, min, max));
          }
        },
        kSettingCfg);
  }
}
