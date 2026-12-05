// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Interface implemented by composite objects that publish structured live tunables. */
public interface ComplexTunable {
  /**
   * Returns a type identifier for dashboard metadata.
   *
   * @return type name
   */
  String getTunableType();

  /**
   * Registers all tunable fields and state readouts on {@code table}.
   *
   * @param table scoped tunable table
   */
  void publishTunable(TunableTable table);

  /**
   * Marks a relative child entry changed on the Java side so {@link TunableRegistry#update()}
   * pushes the refreshed getter value out to backends.
   *
   * @param relativeKey child key relative to this tunable's root path
   */
  default void setChildTunableChanged(String relativeKey) {
    TunableRegistry.markChildChanged(this, relativeKey);
  }
}
