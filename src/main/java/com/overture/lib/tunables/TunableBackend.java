// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/**
 * Pluggable storage backend for {@link Tunables} (NetworkTables by default). Implement and register
 * via {@link Tunables#registerBackend(String, TunableBackend)} in JUnit tests to verify tunable
 * synchronization without a live NetworkTables server.
 */
public interface TunableBackend extends AutoCloseable {
  /** Handle to a single published double entry. */
  interface DoubleHandle extends AutoCloseable {
    /**
     * Pushes a double value out to the backend.
     *
     * @param value value to publish
     */
    void publish(double value);

    /**
     * Polls for a newly written external double value, or returns {@code null} if unchanged.
     *
     * @return latest external value, or {@code null}
     */
    Double pollUpdate();

    /** Releases any backend resources held by this handle. */
    @Override
    default void close() {}
  }

  /** Handle to a single published boolean entry. */
  interface BooleanHandle extends AutoCloseable {
    /**
     * Pushes a boolean value out to the backend.
     *
     * @param value value to publish
     */
    void publish(boolean value);

    /**
     * Polls for a newly written external boolean value, or returns {@code null} if unchanged.
     *
     * @return latest external value, or {@code null}
     */
    Boolean pollUpdate();

    /** Releases any backend resources held by this handle. */
    @Override
    default void close() {}
  }

  /** Handle to a single published integer entry. */
  interface IntHandle extends AutoCloseable {
    /**
     * Pushes an integer value out to the backend.
     *
     * @param value value to publish
     */
    void publish(int value);

    /**
     * Polls for a newly written external integer value, or returns {@code null} if unchanged.
     *
     * @return latest external value, or {@code null}
     */
    Integer pollUpdate();

    /** Releases any backend resources held by this handle. */
    @Override
    default void close() {}
  }

  /**
   * Creates a double handle at {@code fullPath}.
   *
   * @param fullPath normalized slash-prefixed path
   * @param initialValue starting value to publish
   * @param config synchronization options
   * @return live double handle
   */
  DoubleHandle createDouble(String fullPath, double initialValue, TunableConfig config);

  /**
   * Creates a boolean handle at {@code fullPath}.
   *
   * @param fullPath normalized slash-prefixed path
   * @param initialValue starting value to publish
   * @param config synchronization options
   * @return live boolean handle
   */
  BooleanHandle createBoolean(String fullPath, boolean initialValue, TunableConfig config);

  /**
   * Creates an integer handle at {@code fullPath}.
   *
   * @param fullPath normalized slash-prefixed path
   * @param initialValue starting value to publish
   * @param config synchronization options
   * @return live integer handle
   */
  IntHandle createInt(String fullPath, int initialValue, TunableConfig config);

  /** Releases any backend-wide resources when reset or replaced. */
  @Override
  default void close() {}
}
