// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Pluggable storage backend for {@link TunableRegistry} (NetworkTables by default). */
public interface TunableBackend extends AutoCloseable {
  /** Handle to a single published double entry. */
  interface DoubleHandle extends AutoCloseable {
    void publish(double value);

    Double pollUpdate();

    @Override
    default void close() {}
  }

  /** Handle to a single published boolean entry. */
  interface BooleanHandle extends AutoCloseable {
    void publish(boolean value);

    Boolean pollUpdate();

    @Override
    default void close() {}
  }

  /** Handle to a single published integer entry. */
  interface IntHandle extends AutoCloseable {
    void publish(int value);

    Integer pollUpdate();

    @Override
    default void close() {}
  }

  /** Creates a double handle at {@code fullPath}. */
  DoubleHandle createDouble(String fullPath, double initialValue, TunableConfig config);

  /** Creates a boolean handle at {@code fullPath}. */
  BooleanHandle createBoolean(String fullPath, boolean initialValue, TunableConfig config);

  /** Creates an integer handle at {@code fullPath}. */
  IntHandle createInt(String fullPath, int initialValue, TunableConfig config);

  @Override
  default void close() {}
}
