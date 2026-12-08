// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntConsumer;
import java.util.function.IntSupplier;

/** Scoped table builder passed to {@link ComplexTunable#publishTunable(TunableTable)}. */
public interface TunableTable {
  /**
   * Returns a sub-table nested under {@code subPath}. Use inside {@link
   * ComplexTunable#publishTunable} to group related knobs (for example, {@code "Advanced"}).
   *
   * @param subPath relative sub-table name
   * @return nested table view
   */
  TunableTable getTable(String subPath);

  /**
   * Publishes a double entry under this table. Use inside {@link ComplexTunable#publishTunable} for
   * numeric tuning knobs or read-only live metrics.
   *
   * @param key relative key
   * @param getter value supplier
   * @param setter optional value consumer (nullable when {@link TunableOption#IMMUTABLE})
   * @param config synchronization options
   */
  void publishDouble(
      String key, DoubleSupplier getter, DoubleConsumer setter, TunableConfig config);

  /**
   * Publishes a boolean entry under this table. Use for feature toggles, enable switches, or
   * dashboard action triggers (such as a reset button).
   *
   * @param key relative key
   * @param getter value supplier
   * @param setter optional value consumer (nullable when {@link TunableOption#IMMUTABLE})
   * @param config synchronization options
   */
  void publishBoolean(
      String key, BooleanSupplier getter, BooleanConsumer setter, TunableConfig config);

  /**
   * Publishes an integer entry under this table. Use for whole-number thresholds, counts, or mode
   * indices.
   *
   * @param key relative key
   * @param getter value supplier
   * @param setter optional value consumer (nullable when {@link TunableOption#IMMUTABLE})
   * @param config synchronization options
   */
  void publishInt(String key, IntSupplier getter, IntConsumer setter, TunableConfig config);
}
