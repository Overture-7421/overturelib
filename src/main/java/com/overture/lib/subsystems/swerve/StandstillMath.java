// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/**
 * Pure standstill detection equations used by swerve disabled {@link
 * com.overture.lib.subsystems.CoastPolicy}.
 */
final class StandstillMath {
  /** Utility class; not instantiable. */
  private StandstillMath() {}

  /**
   * Returns {@code true} when both planar chassis speed and yaw angular rate are at or below their
   * standstill thresholds.
   *
   * @param vxMps robot-frame +X velocity, in m/s
   * @param vyMps robot-frame +Y velocity, in m/s
   * @param omegaRadPerSec chassis yaw rate, in rad/s
   * @param linearThresholdMps maximum planar speed considered stopped, in m/s
   * @param omegaThresholdRadPerSec maximum angular speed considered stopped, in rad/s
   * @return {@code true} if the chassis is effectively at rest
   */
  static boolean isStopped(
      double vxMps,
      double vyMps,
      double omegaRadPerSec,
      double linearThresholdMps,
      double omegaThresholdRadPerSec) {
    if (!Double.isFinite(vxMps) || !Double.isFinite(vyMps) || !Double.isFinite(omegaRadPerSec)) {
      return false;
    }
    return Math.hypot(vxMps, vyMps) <= linearThresholdMps
        && Math.abs(omegaRadPerSec) <= omegaThresholdRadPerSec;
  }

  /**
   * Accumulates continuous standstill duration in seconds, resetting to zero whenever motion is
   * detected.
   *
   * @param priorStandstillSeconds previously accumulated standstill duration, in seconds
   * @param stopped whether the robot is stopped on the current tick
   * @param dtSeconds elapsed loop period, in seconds
   * @return updated continuous standstill duration, in seconds
   */
  static double updateStandstillSeconds(
      double priorStandstillSeconds, boolean stopped, double dtSeconds) {
    if (!stopped) {
      return 0.0;
    }
    double step = Double.isFinite(dtSeconds) && dtSeconds > 0.0 ? dtSeconds : 0.0;
    return Math.max(0.0, priorStandstillSeconds) + step;
  }
}
