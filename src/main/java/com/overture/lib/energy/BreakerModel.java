// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

/**
 * Stateful Miner's-rule thermal model of an FRC main circuit breaker (default 120 A).
 *
 * <p>Call {@link #update(double, double)} once per control loop with total robot current draw to
 * track normalized thermal damage in {@code [0, 1]} ({@code 0} = cold, {@code 1} = tripped).
 */
public final class BreakerModel {
  /** Normalized heat fraction at which gentle preventive throttling begins. */
  public static final double kWarningHeat = 0.55;

  /** Normalized heat fraction at which aggressive continuous-rating clamping applies. */
  public static final double kCriticalHeat = 0.85;

  private final double ratingAmps;
  private double heat = 0.0;

  /**
   * Constructs a thermal breaker model with the standard FRC 120 A rating. Use this in default
   * robot configurations or unit tests.
   */
  public BreakerModel() {
    this(BreakerThermalMath.kDefaultRatingAmps);
  }

  /**
   * Constructs a thermal breaker model with a custom continuous current rating. Use this only if
   * modeling a non-standard breaker size.
   *
   * @param ratingAmps continuous breaker current rating, in amps (must be positive and finite)
   */
  public BreakerModel(double ratingAmps) {
    if (!Double.isFinite(ratingAmps) || ratingAmps <= 0.0) {
      throw new IllegalArgumentException("ratingAmps must be finite and > 0");
    }
    this.ratingAmps = ratingAmps;
  }

  /**
   * Integrates one control loop of total robot current draw into thermal breaker heat. Called
   * automatically by {@link EnergyBudget}; call directly only in standalone thermal simulations.
   *
   * @param totalCurrentAmps measured or estimated whole-robot current draw, in amps
   * @param dtSeconds elapsed loop period, in seconds
   * @return updated normalized breaker heat in {@code [0, 1]}
   */
  public double update(double totalCurrentAmps, double dtSeconds) {
    heat = BreakerThermalMath.stepHeat(heat, totalCurrentAmps, ratingAmps, dtSeconds);
    return heat;
  }

  /**
   * Returns the current normalized breaker thermal damage in {@code [0, 1]} ({@code 1.0} =
   * tripped). Use this for telemetry dashboards or pre-trip alerts.
   *
   * @return normalized breaker heat in {@code [0, 1]}
   */
  public double getHeat() {
    return heat;
  }

  /**
   * Returns the continuous current rating of this breaker, in amps. Use this when reporting breaker
   * headroom.
   *
   * @return continuous breaker rating, in amps
   */
  public double getRatingAmps() {
    return ratingAmps;
  }

  /**
   * Returns {@code true} when thermal damage has reached the preventive-throttling zone ({@code >=
   * 0.55}). Use this to surface a dashboard thermal warning.
   *
   * @return {@code true} when breaker heat is in the warning band
   */
  public boolean isWarning() {
    return heat >= kWarningHeat;
  }

  /**
   * Returns {@code true} when thermal damage is critically close to tripping ({@code >= 0.85}). Use
   * this for urgent operator alerts or aggressive load shedding.
   *
   * @return {@code true} when breaker heat is critical
   */
  public boolean isCritical() {
    return heat >= kCriticalHeat;
  }

  /**
   * Resets modeled thermal damage back to cold ({@code 0.0}). Use this in tests or after a fresh
   * match start.
   */
  public void reset() {
    heat = 0.0;
  }
}
