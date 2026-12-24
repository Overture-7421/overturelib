// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.ChassisAccels;
import edu.wpi.first.math.MathUtil;

/**
 * Low-pass filter smoothing finite-differentiated 50 Hz chassis accelerations so downstream aiming
 * and shot-compensation loops do not chase single-tick quantization spikes.
 */
final class ChassisAccelFilter {
  private static final double kDefaultTauSeconds = 0.05;

  private double axMps2;
  private double ayMps2;
  private double omegaRadPerSec2;

  /** Constructs a zero-initialized acceleration filter with default {@code 50 ms} time constant. */
  ChassisAccelFilter() {}

  /** Updates the filter with {@code raw} over elapsed period {@code dtSeconds}. */
  ChassisAccels update(ChassisAccels raw, double dtSeconds) {
    double alpha = MathUtil.clamp(dtSeconds / (kDefaultTauSeconds + dtSeconds), 0.15, 0.65);
    axMps2 = step(axMps2, raw.axMetersPerSecondSquared, alpha);
    ayMps2 = step(ayMps2, raw.ayMetersPerSecondSquared, alpha);
    omegaRadPerSec2 = step(omegaRadPerSec2, raw.omegaRadiansPerSecondSquared, alpha);
    return new ChassisAccels(axMps2, ayMps2, omegaRadPerSec2);
  }

  /** Applies one NaN-safe exponential smoothing step. */
  private static double step(double prev, double next, double alpha) {
    return Double.isFinite(next) ? prev + alpha * (next - prev) : prev;
  }
}
