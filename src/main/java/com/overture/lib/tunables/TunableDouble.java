// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Standalone live-tunable double value backed by {@link Tunables}. */
public final class TunableDouble implements AutoCloseable {
  private final String path;
  private double value;

  /** Package-private constructor binding this handle to {@code path}. */
  TunableDouble(String path, double defaultValue) {
    this.path = path;
    this.value = defaultValue;
  }

  /**
   * Returns the current live-tuned double value. Call inside subsystem loops or commands (for
   * example, shooter RPM multipliers or PID setpoints) so dashboard edits take effect immediately
   * without redeploying code.
   *
   * @return current double value
   */
  public double get() {
    return value;
  }

  /**
   * Updates the current value from robot code and schedules a push to the dashboard on the next
   * {@link Tunables#update()}. Use when a button or calibration routine resets a tunable value in
   * code.
   *
   * @param newValue new finite double value
   */
  public void set(double newValue) {
    if (Double.isFinite(newValue) && Double.compare(this.value, newValue) != 0) {
      this.value = newValue;
      Tunables.markPathChanged(path);
    }
  }

  /** Applies an incoming finite backend edit without flagging a redundant push back. */
  void setFromBackend(double newValue) {
    if (Double.isFinite(newValue)) {
      this.value = newValue;
    }
  }

  /** Unregisters this tunable entry from {@link Tunables}. Use during test cleanup or disposal. */
  @Override
  public void close() {
    Tunables.remove(path);
  }
}
