// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Interface implemented by composite objects that publish structured live tunables. */
public interface ComplexTunable {
  /**
   * Returns a type identifier for dashboard metadata (for example, {@code "OverVision"}). Implement
   * this when creating a subsystem or config object published via {@link Tunables#publish}.
   *
   * @return type name
   */
  String getTunableType();

  /**
   * Registers all tunable fields and state readouts on {@code table}. Called automatically once
   * when {@link Tunables#publish(String, ComplexTunable)} publishes this object.
   *
   * @param table scoped tunable table
   */
  void publishTunable(TunableTable table);

  /**
   * Marks a relative child entry changed on the Java side so the next {@link Tunables#update()}
   * pushes the refreshed getter value out to backends. Call this inside setters that modify a
   * published tunable field from robot code.
   *
   * @param relativeKey child key relative to this tunable's root path
   */
  default void setChildTunableChanged(String relativeKey) {
    Tunables.markChildChanged(this, relativeKey);
  }
}
