// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import edu.wpi.first.math.MathUtil;

/**
 * Pure thermal trip-curve and heat-integration equations for an FRC 120 A main circuit breaker
 * (Bussmann 187P / Klixon thermal breaker model, matching 6328's {@code BreakerModel}).
 */
public final class BreakerThermalMath {
  /** Standard FRC main breaker continuous rating, in amps. */
  public static final double kDefaultRatingAmps = 120.0;

  /** Continuous hold multiple below which the breaker never accumulates thermal damage. */
  public static final double kHoldRatio = 1.05;

  /** Curve constant yielding ~22 s trip at 200% rating and ~5.5 s at 300% rating, in seconds. */
  public static final double kTripConstantSeconds = 22.0;

  /** Floor on modeled trip time under severe short-circuit current, in seconds. */
  public static final double kMinTripSeconds = 0.5;

  /** Exponential thermal cooling time constant at zero current, in seconds. */
  public static final double kCoolTauSeconds = 45.0;

  /** Utility class; not instantiable. */
  private BreakerThermalMath() {}

  /**
   * Computes the nominal time-to-trip for a constant load {@code currentAmps} on a breaker rated
   * for {@code ratingAmps}. Use this to inspect breaker headroom or test thermal trip curves.
   *
   * @param currentAmps total robot current draw, in amps
   * @param ratingAmps continuous breaker rating, in amps (typically {@code 120.0})
   * @return time-to-trip in seconds, or {@link Double#POSITIVE_INFINITY} below the hold threshold
   */
  public static double tripTimeSeconds(double currentAmps, double ratingAmps) {
    double safeRating =
        Math.max(1.0, Double.isFinite(ratingAmps) ? ratingAmps : kDefaultRatingAmps);
    double safeCurrent = Double.isFinite(currentAmps) ? Math.max(0.0, currentAmps) : 0.0;
    double ratio = safeCurrent / safeRating;
    if (ratio <= kHoldRatio) {
      return Double.POSITIVE_INFINITY;
    }
    double excess = ratio - 1.0;
    return Math.max(kMinTripSeconds, kTripConstantSeconds / (excess * excess));
  }

  /**
   * Integrates one Miner's-rule thermal step on normalized breaker heat in {@code [0, 1]} ({@code
   * 0} = cold, {@code 1} = tripped). Use this inside {@link BreakerModel} or offline simulations.
   *
   * @param priorHeat prior normalized thermal damage in {@code [0, 1]}
   * @param currentAmps total robot current draw during this step, in amps
   * @param ratingAmps continuous breaker rating, in amps
   * @param dtSeconds elapsed step duration, in seconds
   * @return updated normalized breaker heat in {@code [0, 1]}
   */
  public static double stepHeat(
      double priorHeat, double currentAmps, double ratingAmps, double dtSeconds) {
    double heat = Double.isFinite(priorHeat) ? MathUtil.clamp(priorHeat, 0.0, 1.0) : 0.0;
    if (!Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      return heat;
    }
    double safeRating =
        Math.max(1.0, Double.isFinite(ratingAmps) ? ratingAmps : kDefaultRatingAmps);
    double safeCurrent = Double.isFinite(currentAmps) ? Math.max(0.0, currentAmps) : 0.0;
    double ratio = safeCurrent / safeRating;
    if (ratio > kHoldRatio) {
      double tripSec = tripTimeSeconds(safeCurrent, safeRating);
      return MathUtil.clamp(heat + dtSeconds / tripSec, 0.0, 1.0);
    }
    if (heat <= 0.0) {
      return 0.0;
    }
    double loadFrac = MathUtil.clamp(ratio / kHoldRatio, 0.0, 1.0);
    double coolRate = (1.0 - 0.5 * loadFrac * loadFrac) / kCoolTauSeconds;
    double next = heat * Math.exp(-dtSeconds * coolRate);
    return next < 1e-9 ? 0.0 : next;
  }

  /**
   * Computes the safe total robot current ceiling from normalized breaker heat. Leaves the ceiling
   * untouched at {@code maxTotalAmps} below {@code throttleStartHeat}, ramps down to {@code 0.95 *
   * ratingAmps} at {@code criticalHeat}, and further down to {@code 0.75 * ratingAmps} near trip.
   *
   * @param heat normalized breaker heat in {@code [0, 1]}
   * @param ratingAmps continuous breaker rating, in amps
   * @param throttleStartHeat heat fraction where gentle throttling begins (e.g. {@code 0.55})
   * @param criticalHeat heat fraction where continuous hold-below-rating cap applies (e.g. {@code
   *     0.85})
   * @param maxTotalAmps unconstrained total robot current ceiling when cool, in amps
   * @return safe total robot current ceiling, in amps
   */
  public static double thermalTotalBudgetAmps(
      double heat,
      double ratingAmps,
      double throttleStartHeat,
      double criticalHeat,
      double maxTotalAmps) {
    double safeRating = Math.max(1.0, ratingAmps);
    double safeHeat = Double.isFinite(heat) ? MathUtil.clamp(heat, 0.0, 1.0) : 0.0;
    if (safeHeat <= throttleStartHeat) {
      return Double.POSITIVE_INFINITY;
    }
    double rampStartAmps = Math.min(Math.max(safeRating, maxTotalAmps), 1.5 * safeRating);
    double holdCapAmps = 0.95 * safeRating;
    if (safeHeat <= criticalHeat) {
      double span = Math.max(1e-6, criticalHeat - throttleStartHeat);
      double frac = MathUtil.clamp((safeHeat - throttleStartHeat) / span, 0.0, 1.0);
      return rampStartAmps + frac * (holdCapAmps - rampStartAmps);
    }
    double emergencyCapAmps = 0.75 * safeRating;
    double tailSpan = Math.max(1e-6, 1.0 - criticalHeat);
    double tailFrac = MathUtil.clamp((safeHeat - criticalHeat) / tailSpan, 0.0, 1.0);
    return holdCapAmps + tailFrac * (emergencyCapAmps - holdCapAmps);
  }
}
