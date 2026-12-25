// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import org.wpilib.hardware.power.PowerDistribution;

/**
 * Adapter exposing whole-robot total current from a WPILib {@link PowerDistribution} (PDH or PDP)
 * as a NaN-safe {@link DoubleSupplier} for {@link EnergyBudget}.
 *
 * <p>Automatically backs off polling after repeated invalid/missing CAN reads so a disconnected PDH
 * or passive PDP 2.0 cannot flood Driver Station error logs or overrun the 20 ms robot loop.
 */
public final class PowerDistributionCurrentSource implements DoubleSupplier {
  static final int kMaxConsecutiveFailures = 5;
  static final int kRetryIntervalCalls = 250;

  private final DoubleSupplier rawCurrentSupplier;
  private int consecutiveFailures = 0;
  private int backoffCallsRemaining = 0;

  /**
   * Wraps a {@link PowerDistribution} instance so {@link EnergyBudget} can read whole-robot current
   * directly from hardware or the emulator. Pass this to {@code
   * SwerveChassisConfig.Builder#powerDistribution(PowerDistribution)}.
   *
   * @param powerDistribution WPILib PDH or PDP instance
   */
  public PowerDistributionCurrentSource(PowerDistribution powerDistribution) {
    this(Objects.requireNonNull(powerDistribution, "powerDistribution")::getTotalCurrent);
  }

  /** Package-private constructor injecting a raw current supplier for deterministic unit tests. */
  PowerDistributionCurrentSource(DoubleSupplier rawCurrentSupplier) {
    this.rawCurrentSupplier = Objects.requireNonNull(rawCurrentSupplier, "rawCurrentSupplier");
  }

  /**
   * Reads total current draw in amps from the underlying PDH/PDP, returning {@link Double#NaN} if
   * the reading is non-finite, non-positive, or in missing-CAN backoff (so callers fall back to
   * summed subsystem draw cleanly without stalling the main loop).
   *
   * @return measured total current draw in amps, or {@link Double#NaN} when unavailable
   */
  @Override
  public double getAsDouble() {
    if (backoffCallsRemaining > 0) {
      backoffCallsRemaining--;
      return Double.NaN;
    }
    double total;
    try {
      total = rawCurrentSupplier.getAsDouble();
    } catch (RuntimeException ex) {
      total = Double.NaN;
    }
    if (Double.isFinite(total) && total > 0.0) {
      consecutiveFailures = 0;
      return total;
    }
    consecutiveFailures++;
    if (consecutiveFailures >= kMaxConsecutiveFailures) {
      backoffCallsRemaining = kRetryIntervalCalls;
    }
    return Double.NaN;
  }
}
