// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import edu.wpi.first.math.MathUtil;

/**
 * Pure priority-tiered current allocation and hardware limit quantization equations used by {@link
 * EnergyBudget}.
 */
public final class CurrentBudgetMath {
  /** Utility class; not instantiable. */
  private CurrentBudgetMath() {}

  /**
   * Allocates {@code totalAvailableAmps} across consumers ordered from highest priority (index 0)
   * to lowest priority (last index). Every consumer first receives its minimum floor (scaled down
   * only if total falls below the sum of floors), then remaining current fills consumers up to
   * their maximum allowance in strict priority order.
   *
   * @param totalAvailableAmps total allocatable current across all listed consumers, in amps
   * @param minAmps per-consumer floor currents in priority order, in amps
   * @param maxAmps per-consumer nominal ceiling currents in priority order, in amps
   * @return allocated current allowance per consumer, in amps
   */
  public static double[] allocateByPriority(
      double totalAvailableAmps, double[] minAmps, double[] maxAmps) {
    int n = Math.min(minAmps.length, maxAmps.length);
    double[] out = new double[n];
    if (n == 0) {
      return out;
    }
    double available =
        Double.isFinite(totalAvailableAmps) ? Math.max(0.0, totalAvailableAmps) : 0.0;
    double floorSum = assignFloors(n, minAmps, out);
    if (available <= floorSum) {
      scaleProportional(out, floorSum > 1e-6 ? available / floorSum : 0.0);
      return out;
    }
    double remaining = available - floorSum;
    for (int i = 0; i < n && remaining > 0.0; i++) {
      double ceiling = Math.max(out[i], maxAmps[i]);
      double grant = Math.min(remaining, ceiling - out[i]);
      out[i] += grant;
      remaining -= grant;
    }
    return out;
  }

  /**
   * Quantizes a hardware current limit downward onto fixed {@code stepAmps} buckets clamped into
   * {@code [minAmps, maxAmps]} so TalonFX config updates never chatter on tiny fluctuations.
   *
   * @param rawLimitAmps desired unquantized current limit, in amps
   * @param stepAmps quantization step size, in amps (e.g. {@code 5.0})
   * @param minAmps lower clamp bound, in amps
   * @param maxAmps upper clamp bound, in amps
   * @return quantized hardware current limit, in amps
   */
  public static double quantizeLimitAmps(
      double rawLimitAmps, double stepAmps, double minAmps, double maxAmps) {
    double low = Math.max(0.0, minAmps);
    double high = Math.max(low, maxAmps);
    if (!Double.isFinite(rawLimitAmps)) {
      return high;
    }
    double clamped = MathUtil.clamp(rawLimitAmps, low, high);
    if (!Double.isFinite(stepAmps) || stepAmps <= 0.0) {
      return clamped;
    }
    double quantized = Math.floor(clamped / stepAmps) * stepAmps;
    return MathUtil.clamp(quantized, low, high);
  }

  /** Initializes {@code out} with non-negative consumer floors and returns their sum. */
  private static double assignFloors(int n, double[] minAmps, double[] out) {
    double sum = 0.0;
    for (int i = 0; i < n; i++) {
      double floor = Double.isFinite(minAmps[i]) ? Math.max(0.0, minAmps[i]) : 0.0;
      out[i] = floor;
      sum += floor;
    }
    return sum;
  }

  /** Scales every entry of {@code values} by {@code factor}. */
  private static void scaleProportional(double[] values, double factor) {
    for (int i = 0; i < values.length; i++) {
      values[i] *= factor;
    }
  }
}
