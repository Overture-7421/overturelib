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

  private SlipAwarePoseEstimatorTunables() {}

  /**
   * Binds all core, advanced, and read-only pose estimator dashboard entries under {@code table}.
   * Invoked by {@link SlipAwarePoseEstimator#publishTunable(TunableTable)}.
   */
  static void publish(
      SlipAwarePoseEstimator estimator, SlipAwarePoseEstimator.Config config, TunableTable table) {
    TunableTable adv = table.getTable("Advanced");

    // 1. Odometry (2 core + 2 advanced)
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

    // 2. Slip (2 core + 3 advanced)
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

    // 3. ImuBlend (1 core + 4 advanced)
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

    // 4. Vision (2 core + 7 advanced)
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
    publishClampedDouble(
        adv,
        "Vision/MinDistance",
        () -> config.visionMinDistanceMeters,
        v -> config.visionMinDistanceMeters = v,
        0.1,
        2.0);

    // 5. Gates (2 core + 6 advanced)
    publishClampedDouble(
        table,
        "Gates/MaxMahalanobisSq",
        () -> config.maxMahalanobisSquared,
        v -> config.maxMahalanobisSquared = v,
        5.0,
        100.0);
    publishClampedDouble(
        table,
        "Gates/PositionGateMin",
        () -> config.positionGateMinMeters,
        v -> config.positionGateMinMeters = v,
        0.1,
        5.0);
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

    // 6. CameraOffsets (3 core + 7 advanced)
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

    // 7. Read-only State (4)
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
