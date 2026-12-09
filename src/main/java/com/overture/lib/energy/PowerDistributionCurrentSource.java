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
 */
public final class PowerDistributionCurrentSource implements DoubleSupplier {
  private final PowerDistribution pdh;

  /**
   * Wraps a {@link PowerDistribution} instance so {@link EnergyBudget} can read whole-robot current
   * directly from hardware or the emulator. Pass this to {@code
   * SwerveChassisConfig.Builder#powerDistribution(PowerDistribution)}.
   *
   * @param powerDistribution WPILib PDH or PDP instance
   */
  public PowerDistributionCurrentSource(PowerDistribution powerDistribution) {
    this.pdh = Objects.requireNonNull(powerDistribution, "powerDistribution");
  }

  /**
   * Reads total current draw in amps from the underlying PDH/PDP, returning {@link Double#NaN} if
   * the reading is non-finite or non-positive (so callers can fall back to summed subsystem draw).
   *
   * @return measured total current draw in amps, or {@link Double#NaN} when unavailable
   */
  @Override
  public double getAsDouble() {
    double total = pdh.getTotalCurrent();
    return Double.isFinite(total) && total > 0.0 ? total : Double.NaN;
  }
}
