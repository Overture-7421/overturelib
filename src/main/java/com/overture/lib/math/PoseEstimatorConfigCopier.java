// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/** Package-private value-copier and range-clamper for {@link SlipAwarePoseEstimator.Config}. */
final class PoseEstimatorConfigCopier {
  /** Utility class; not instantiable. */
  private PoseEstimatorConfigCopier() {}

  /**
   * Copies all configuration fields from {@code src} into {@code dst}, clamping each numeric field
   * into its valid range with finite fallbacks.
   *
   * @param src source configuration
   * @param dst destination configuration mutated in place
   */
  static void copyInto(SlipAwarePoseEstimator.Config src, SlipAwarePoseEstimator.Config dst) {
    copyInitAndOdometry(src, dst);
    copySlipAndBlend(src, dst);
    copyVisionAndGates(src, dst);
    copyCameraOffsets(src, dst);
  }

  /** Copies initialization, history, and base odometry noise fields with clamping. */
  private static void copyInitAndOdometry(
      SlipAwarePoseEstimator.Config src, SlipAwarePoseEstimator.Config dst) {
    dst.historyWindowSeconds = clampFinite(src.historyWindowSeconds, 0.1, 10.0, 1.5);
    dst.initialPositionStdDevMeters =
        clampFinite(src.initialPositionStdDevMeters, 1e-4, 10.0, 0.02);
    dst.initialHeadingStdDevRadians =
        clampFinite(src.initialHeadingStdDevRadians, 1e-4, Math.PI, 0.008);
    dst.resetHeadingStdDevRadians =
        clampFinite(src.resetHeadingStdDevRadians, 1e-4, Math.PI, 0.005);
    dst.initialCameraOffsetStdDevMeters =
        clampFinite(src.initialCameraOffsetStdDevMeters, 1e-4, 0.5, 0.04);
    dst.initialCameraYawOffsetStdDevRadians =
        clampFinite(src.initialCameraYawOffsetStdDevRadians, 1e-4, 0.5, 0.035);
    dst.initialCameraSlots = MathUtil.clamp(src.initialCameraSlots, 1, 64);
    dst.odometryPositionNoiseMeters =
        clampFinite(src.odometryPositionNoiseMeters, 0.0, 0.05, 0.003);
    dst.odometryDistanceNoise = clampFinite(src.odometryDistanceNoise, 0.0, 0.2, 0.022);
    dst.odometryHeadingNoiseRadians =
        clampFinite(src.odometryHeadingNoiseRadians, 0.0, 0.02, 0.0004);
    dst.odometryTurnNoise = clampFinite(src.odometryTurnNoise, 0.0, 0.1, 0.004);
    dst.tiltDeweightStartDegrees = clampFinite(src.tiltDeweightStartDegrees, 0.5, 20.0, 4.0);
    dst.tiltDeweightMaxDegrees =
        clampFinite(src.tiltDeweightMaxDegrees, dst.tiltDeweightStartDegrees + 1.0, 60.0, 25.0);
    dst.tiltMaxNoiseMultiplier = clampFinite(src.tiltMaxNoiseMultiplier, 1.0, 20.0, 4.0);
    dst.disabledOdometryNoiseMultiplier =
        clampFinite(src.disabledOdometryNoiseMultiplier, 1.0, 25.0, 5.0);
  }

  /** Copies wheel-slip detection and optional IMU velocity blending fields with clamping. */
  private static void copySlipAndBlend(
      SlipAwarePoseEstimator.Config src, SlipAwarePoseEstimator.Config dst) {
    dst.slipReactionThresholdMetersPerSecondSquared =
        clampFinite(src.slipReactionThresholdMetersPerSecondSquared, 0.5, 15.0, 5.5);
    dst.slipKinematicThresholdMetersPerSecond =
        clampFinite(src.slipKinematicThresholdMetersPerSecond, 0.05, 5.0, 0.45);
    dst.slipGyroOmegaThresholdRadPerSec =
        clampFinite(src.slipGyroOmegaThresholdRadPerSec, 0.1, 10.0, 0.75);
    dst.slipAlongGain = clampFinite(src.slipAlongGain, 0.0, 5.0, 1.4);
    dst.slipFilterSmoothing = clampFinite(src.slipFilterSmoothing, 0.0, 0.95, 0.72);
    dst.slipIsotropicNoiseMeters = clampFinite(src.slipIsotropicNoiseMeters, 0.0, 0.2, 0.012);
    dst.slipHeadingNoiseRadians = clampFinite(src.slipHeadingNoiseRadians, 0.0, 0.05, 0.0015);
    dst.imuVelocityBlendEnabled = src.imuVelocityBlendEnabled;
    dst.imuBlendThresholdMetersPerSecondSquared =
        clampFinite(src.imuBlendThresholdMetersPerSecondSquared, 0.5, 10.0, 3.0);
    dst.imuBlendWheelTrustFalloff = clampFinite(src.imuBlendWheelTrustFalloff, 0.0, 5.0, 0.85);
    dst.imuBlendMinWheelTrust = clampFinite(src.imuBlendMinWheelTrust, 0.0, 1.0, 0.12);
    dst.imuBlendMaxWheelTrust = clampFinite(src.imuBlendMaxWheelTrust, 0.0, 1.0, 0.90);
  }

  /** Copies vision noise shaping, Mahalanobis gating, and crash-recovery fields with clamping. */
  private static void copyVisionAndGates(
      SlipAwarePoseEstimator.Config src, SlipAwarePoseEstimator.Config dst) {
    dst.visionTrustScale = clampFinite(src.visionTrustScale, 0.1, 10.0, 1.0);
    dst.maxSingleTagDistanceMeters = clampFinite(src.maxSingleTagDistanceMeters, 0.0, 20.0, 0.0);
    dst.visionRangeNoiseBaseMeters = clampFinite(src.visionRangeNoiseBaseMeters, 0.0, 1.0, 0.025);
    dst.visionRangeNoisePerMeterSquared =
        clampFinite(src.visionRangeNoisePerMeterSquared, 0.0, 1.0, 0.015);
    dst.visionCrossNoiseBaseMeters = clampFinite(src.visionCrossNoiseBaseMeters, 0.0, 1.0, 0.018);
    dst.visionCrossNoisePerMeterSquared =
        clampFinite(src.visionCrossNoisePerMeterSquared, 0.0, 1.0, 0.009);
    dst.visionHeadingNoiseBaseRadians =
        clampFinite(src.visionHeadingNoiseBaseRadians, 0.0, 1.0, 0.08);
    dst.visionHeadingNoisePerMeterSquared =
        clampFinite(src.visionHeadingNoisePerMeterSquared, 0.0, 1.0, 0.025);
    dst.visionMinDistanceMeters = clampFinite(src.visionMinDistanceMeters, 0.1, 2.0, 0.4);
    dst.maxMahalanobisSquared = clampFinite(src.maxMahalanobisSquared, 5.0, 100.0, 22.0);
    dst.positionGateMinMeters = clampFinite(src.positionGateMinMeters, 0.1, 5.0, 0.70);
    dst.softMahalanobisSquared = clampFinite(src.softMahalanobisSquared, 1.0, 22.0, 3.24);
    dst.softMahalanobisInflation = clampFinite(src.softMahalanobisInflation, 0.0, 5.0, 0.85);
    dst.positionGateSigmas = clampFinite(src.positionGateSigmas, 1.0, 10.0, 4.5);
    dst.positionGateMarginMeters = clampFinite(src.positionGateMarginMeters, 0.0, 2.0, 0.35);
    dst.recoveryConsecutiveRejects = MathUtil.clamp(src.recoveryConsecutiveRejects, 1, 10);
    dst.recoveryMaxAmbiguity = clampFinite(src.recoveryMaxAmbiguity, 0.0, 1.0, 0.25);
  }

  /** Copies online camera mounting offset learning settings with range clamping. */
  private static void copyCameraOffsets(
      SlipAwarePoseEstimator.Config src, SlipAwarePoseEstimator.Config dst) {
    dst.learnCameraOffsets = src.learnCameraOffsets;
    dst.applyCameraOffsets = src.applyCameraOffsets;
    dst.cameraOffsetLearningGain = clampFinite(src.cameraOffsetLearningGain, 0.0, 1.0, 0.25);
    dst.cameraMaxOffsetMeters = clampFinite(src.cameraMaxOffsetMeters, 0.0, 0.3, 0.09);
    dst.cameraMaxYawOffsetRadians = clampFinite(src.cameraMaxYawOffsetRadians, 0.0, 0.3, 0.08);
    dst.cameraLearnMaxPositionVarianceMetersSquared =
        clampFinite(src.cameraLearnMaxPositionVarianceMetersSquared, 0.001, 0.1, 0.012);
    dst.cameraLearnMaxMahalanobisSquared =
        clampFinite(src.cameraLearnMaxMahalanobisSquared, 0.5, 22.0, 4.5);
    dst.cameraLearnMaxAmbiguity = clampFinite(src.cameraLearnMaxAmbiguity, 0.0, 1.0, 0.22);
    dst.cameraLearnMaxTurnRateRadiansPerSecond =
        clampFinite(src.cameraLearnMaxTurnRateRadiansPerSecond, 0.1, 10.0, 1.5);
  }

  /** Clamps {@code v} into {@code [min, max]}, returning {@code fallback} when non-finite. */
  private static double clampFinite(double v, double min, double max, double fallback) {
    return Double.isFinite(v) ? MathUtil.clamp(v, min, max) : fallback;
  }
}
