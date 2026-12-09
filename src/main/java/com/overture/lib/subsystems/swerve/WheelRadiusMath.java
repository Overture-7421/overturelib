// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * Pure stateless geometry and wheel-radius estimation equations for {@link
 * WheelRadiusCharacterizationCommand} (inspired by 6328's wheel-radius characterization routine).
 *
 * <p>All distances are in meters and all angles in radians.
 */
public final class WheelRadiusMath {
  private static final double kMinWheelTravelRadians = 1e-4;

  /** Utility class; not instantiable. */
  private WheelRadiusMath() {}

  /**
   * Computes the mean radial distance from the robot center to all swerve modules, in meters.
   *
   * @param moduleLocations 4 wheel positions in robot coordinates, in meters
   * @return average corner radius {@code R_avg}, in meters
   */
  public static double averageDriveRadiusMeters(Translation2d[] moduleLocations) {
    if (moduleLocations == null || moduleLocations.length == 0) {
      return 0.0;
    }
    double sum = 0.0;
    for (int i = 0; i < moduleLocations.length; i++) {
      Translation2d loc = moduleLocations[i];
      sum += Math.hypot(loc.getX(), loc.getY());
    }
    return sum / moduleLocations.length;
  }

  /**
   * Computes the mean absolute angular wheel rotation (in radians) traveled across all modules from
   * start distances and current linear wheel distances, dividing out the configured nominal radius.
   *
   * @param startDistancesMeters initial linear distances captured after wheel orientation settle
   * @param currentDistancesMeters current linear wheel distances, in meters
   * @param configuredWheelRadiusMeters wheel radius currently configured in the chassis, in meters
   * @return mean absolute wheel angular travel across all modules, in radians
   */
  public static double meanWheelDeltaRadians(
      double[] startDistancesMeters,
      double[] currentDistancesMeters,
      double configuredWheelRadiusMeters) {
    if (startDistancesMeters == null
        || currentDistancesMeters == null
        || startDistancesMeters.length == 0
        || startDistancesMeters.length != currentDistancesMeters.length
        || !Double.isFinite(configuredWheelRadiusMeters)
        || configuredWheelRadiusMeters <= 0.0) {
      return 0.0;
    }
    double sumRad = 0.0;
    for (int i = 0; i < startDistancesMeters.length; i++) {
      sumRad +=
          Math.abs(currentDistancesMeters[i] - startDistancesMeters[i])
              / configuredWheelRadiusMeters;
    }
    return sumRad / startDistancesMeters.length;
  }

  /**
   * Estimates the true physical tire radius from accumulated gyro yaw rotation and mean wheel
   * angular travel during an in-place spin ({@code r = R_avg * |deltaGyro| / avgWheelRad}).
   *
   * @param accumulatedGyroRad total unwrapped gyro yaw rotation since capture, in radians
   * @param meanWheelTravelRad mean absolute wheel rotation across all modules, in radians
   * @param averageDriveRadiusMeters mean radial distance from robot center to modules, in meters
   * @return estimated physical wheel radius in meters, or {@link Double#NaN} if insufficient motion
   */
  public static double estimateWheelRadiusMeters(
      double accumulatedGyroRad, double meanWheelTravelRad, double averageDriveRadiusMeters) {
    if (!Double.isFinite(accumulatedGyroRad)
        || !Double.isFinite(meanWheelTravelRad)
        || !Double.isFinite(averageDriveRadiusMeters)
        || meanWheelTravelRad < kMinWheelTravelRadians
        || averageDriveRadiusMeters <= 0.0) {
      return Double.NaN;
    }
    return (averageDriveRadiusMeters * Math.abs(accumulatedGyroRad)) / meanWheelTravelRad;
  }

  /**
   * Computes a smooth linear angular-velocity ramp from {@code 0} up to {@code maxOmegaRadPerSec}.
   *
   * @param elapsedSeconds time elapsed since ramp start, in seconds
   * @param rampRateRadPerSec2 angular acceleration rate, in rad/s^2
   * @param maxOmegaRadPerSec target steady spin speed (may be positive or negative), in rad/s
   * @return ramped angular velocity command, in rad/s
   */
  public static double rampOmegaRadPerSec(
      double elapsedSeconds, double rampRateRadPerSec2, double maxOmegaRadPerSec) {
    if (!Double.isFinite(elapsedSeconds) || elapsedSeconds <= 0.0) {
      return 0.0;
    }
    double mag =
        Math.min(Math.abs(maxOmegaRadPerSec), Math.max(0.1, rampRateRadPerSec2) * elapsedSeconds);
    return Math.copySign(mag, maxOmegaRadPerSec);
  }
}
