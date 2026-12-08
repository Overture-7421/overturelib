// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import java.util.Map;

/**
 * An interpolating lookup table that can be populated in a single expression, the Java counterpart
 * of the C++ initializer-list constructor.
 */
public class InterpolatingTable extends InterpolatingDoubleTreeMap {
  /**
   * Constructs an empty interpolating lookup table. Use this when points will be added dynamically
   * via {@code put(key, value)} during initialization.
   */
  public InterpolatingTable() {
    super();
  }

  /**
   * Constructs an interpolating lookup table seeded from an existing map of key/value pairs. Use
   * this when loading empirical shooter, hood, or time-of-flight curves from a {@link Map}.
   *
   * @param table the entries to seed the table with
   */
  public InterpolatingTable(Map<Double, Double> table) {
    super();
    table.forEach(this::put);
  }

  /**
   * Constructs an interpolating lookup table inline from alternating key/value pairs. Use this in
   * constants classes for distance-to-RPM, distance-to-hood-angle, or distance-to-flight-time
   * lookup tables (such as the input to {@link TargetingWhileMoving}).
   *
   * @param keysAndValues alternating key, value, key, value... entries
   * @throws IllegalArgumentException if an odd number of arguments is given
   */
  public InterpolatingTable(double... keysAndValues) {
    super();
    if (keysAndValues.length % 2 != 0) {
      throw new IllegalArgumentException(
          "InterpolatingTable requires an even number of arguments (key, value pairs)");
    }
    for (int i = 0; i < keysAndValues.length; i += 2) {
      put(keysAndValues[i], keysAndValues[i + 1]);
    }
  }
}
