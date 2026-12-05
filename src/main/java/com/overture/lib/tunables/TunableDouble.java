// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Standalone live-tunable double value backed by {@link TunableRegistry}. */
public final class TunableDouble implements AutoCloseable {
  private final String path;
  private double value;

  TunableDouble(String path, double defaultValue) {
    this.path = path;
    this.value = defaultValue;
  }

  /**
   * Returns the current value.
   *
   * @return current double value
   */
  public double get() {
    return value;
  }

  /**
   * Updates the current value from code and schedules a backend push.
   *
   * @param newValue new double value
   */
  public void set(double newValue) {
    if (Double.isFinite(newValue) && Double.compare(this.value, newValue) != 0) {
      this.value = newValue;
      TunableRegistry.markPathChanged(path);
    }
  }

  void setFromBackend(double newValue) {
    if (Double.isFinite(newValue)) {
      this.value = newValue;
    }
  }

  @Override
  public void close() {
    TunableRegistry.remove(path);
  }
}
