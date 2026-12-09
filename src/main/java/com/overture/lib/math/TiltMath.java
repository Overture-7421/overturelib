// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/**
 * Pure chassis-tilt odometry de-weighting equations inspired by 6328's tilt-aware localization.
 *
 * <p>When a robot climbs a ramp, drives over a field bump, or tips on a game piece, wheel contact
 * normals drop and wheels spin or lift, causing raw wheel odometry to over-read planar field
 * travel. Scaling down planar twist translation and inflating odometry process noise smoothly above
 * a deadband threshold lets the gyro and vision hold pose accurately across ramps and bumps while
 * leaving flat-floor odometry completely unchanged.
 */
final class TiltMath {
  /** Utility class; not instantiable. */
  private TiltMath() {}

  /**
   * Computes combined chassis tilt magnitude from pitch and roll angles.
   *
   * @param pitchDegrees chassis pitch angle, in degrees (non-finite treated as 0)
   * @param rollDegrees chassis roll angle, in degrees (non-finite treated as 0)
   * @return combined tilt magnitude {@code hypot(pitch, roll)}, in degrees
   */
  static double totalTiltDegrees(double pitchDegrees, double rollDegrees) {
    double p = Double.isFinite(pitchDegrees) ? pitchDegrees : 0.0;
    double r = Double.isFinite(rollDegrees) ? rollDegrees : 0.0;
    return Math.hypot(p, r);
  }

  /**
   * Computes the planar odometry translation scale factor in {@code [0, 1]} for a given chassis
   * tilt magnitude.
   *
   * <p>Returns {@code 1.0} at or below {@code startDegrees}, projects wheel travel onto the
   * horizontal plane via {@code cos(tilt)} through normal drivable ramp slopes (up to {@code 18
   * deg}), and smoothly ramps additional slip/tipping de-weighting down to {@code 0.0} at {@code
   * maxDegrees}.
   *
   * @param tiltDegrees combined chassis tilt magnitude, in degrees
   * @param startDegrees tilt deadband below which translation is untouched, in degrees
   * @param maxDegrees tilt angle at which wheel planar translation is fully zeroed, in degrees
   * @return planar translation multiplier in {@code [0, 1]}
   */
  static double translationScale(double tiltDegrees, double startDegrees, double maxDegrees) {
    if (!Double.isFinite(tiltDegrees) || tiltDegrees <= startDegrees) {
      return 1.0;
    }
    if (tiltDegrees >= maxDegrees) {
      return 0.0;
    }
    double geometricCos = Math.cos(Math.toRadians(Math.min(tiltDegrees, 89.0)));
    double steepStart = Math.min(maxDegrees, Math.max(startDegrees, 18.0));
    if (tiltDegrees <= steepStart) {
      return geometricCos;
    }
    double steepSpan = Math.max(1e-6, maxDegrees - steepStart);
    double steepFrac = MathUtil.clamp((tiltDegrees - steepStart) / steepSpan, 0.0, 1.0);
    return geometricCos * (1.0 - steepFrac);
  }

  /**
   * Computes the odometry planar 1-sigma process-noise multiplier in {@code [1, maxMultiplier]} for
   * a given chassis tilt magnitude.
   *
   * @param tiltDegrees combined chassis tilt magnitude, in degrees
   * @param startDegrees tilt deadband below which noise is untouched, in degrees
   * @param maxDegrees tilt angle at which maximum noise inflation is reached, in degrees
   * @param maxMultiplier maximum 1-sigma noise multiplier at {@code maxDegrees} (at least {@code
   *     1.0})
   * @return planar process-noise std-dev multiplier in {@code [1, maxMultiplier]}
   */
  static double noiseInflationFactor(
      double tiltDegrees, double startDegrees, double maxDegrees, double maxMultiplier) {
    double cappedMax = Math.max(1.0, Double.isFinite(maxMultiplier) ? maxMultiplier : 1.0);
    double frac = normalizedTiltFraction(tiltDegrees, startDegrees, maxDegrees);
    return 1.0 + frac * (cappedMax - 1.0);
  }

  /**
   * Computes normalized tilt progress in {@code [0, 1]} between {@code startDeg} and {@code
   * maxDeg}.
   */
  private static double normalizedTiltFraction(
      double tiltDegrees, double startDegrees, double maxDegrees) {
    if (!Double.isFinite(tiltDegrees) || tiltDegrees <= startDegrees) {
      return 0.0;
    }
    double span = Math.max(1e-6, maxDegrees - startDegrees);
    return MathUtil.clamp((tiltDegrees - startDegrees) / span, 0.0, 1.0);
  }
}
