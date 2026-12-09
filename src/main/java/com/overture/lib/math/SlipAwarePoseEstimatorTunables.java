// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorParam.BoolParam;
import com.overture.lib.math.PoseEstimatorParam.DoubleParam;
import com.overture.lib.math.PoseEstimatorParam.IntParam;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableTable;

/**
 * Package-private dashboard tunable wiring for {@link SlipAwarePoseEstimator}.
 *
 * <p>Iterates {@link PoseEstimatorParam} directly so every tunable path, range clamp, and
 * cross-field invariant matches {@link SlipAwarePoseEstimator.Config} with zero duplication.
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
   * Binds all core, advanced, action, and read-only pose estimator dashboard entries under {@code
   * table}. Invoked by {@link SlipAwarePoseEstimator#publishTunable(TunableTable)}.
   *
   * @param estimator live pose estimator instance for actions and read-only diagnostics
   * @param config live estimator configuration mutated through validated setters
   * @param table destination tunable table
   */
  static void publish(
      SlipAwarePoseEstimator estimator, SlipAwarePoseEstimator.Config config, TunableTable table) {
    TunableTable adv = table.getTable("Advanced");
    publishParams(config, table, adv);
    publishActionsAndState(estimator, table);
  }

  /**
   * Publishes every tunable double, integer, and boolean declared in {@link PoseEstimatorParam}.
   */
  private static void publishParams(
      SlipAwarePoseEstimator.Config config, TunableTable table, TunableTable adv) {
    for (DoubleParam p : DoubleParam.VALUES) {
      if (p.ntKey != null) {
        TunableTable dest = p.advanced ? adv : table;
        dest.publishDouble(p.ntKey, () -> config.get(p), v -> config.setLive(p, v), kSettingCfg);
      }
    }
    for (IntParam p : IntParam.VALUES) {
      if (p.ntKey != null) {
        TunableTable dest = p.advanced ? adv : table;
        dest.publishInt(p.ntKey, () -> config.get(p), v -> config.setLive(p, v), kSettingCfg);
      }
    }
    for (BoolParam p : BoolParam.VALUES) {
      if (p.ntKey != null) {
        TunableTable dest = p.advanced ? adv : table;
        dest.publishBoolean(p.ntKey, () -> config.get(p), v -> config.setLive(p, v), kSettingCfg);
      }
    }
  }

  /** Publishes the camera-offset reset action and read-only uncertainty/slip diagnostics. */
  private static void publishActionsAndState(SlipAwarePoseEstimator estimator, TunableTable table) {
    table.publishBoolean(
        "CameraOffsets/Reset",
        () -> false,
        v -> {
          if (v) {
            estimator.resetLearnedCameraOffsets();
          }
        },
        kActionCfg);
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
}
