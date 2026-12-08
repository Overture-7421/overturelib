// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.units.Measure;
import edu.wpi.first.util.struct.Struct;

/**
 * Substitutable recording backend seam behind {@link Logging}.
 *
 * <p>Production code routes through Phoenix {@link com.ctre.phoenix6.SignalLogger}; JUnit tests
 * implement this interface and install it via {@link Logging#registerSink(LogSink)} to verify
 * logged values without Phoenix desktop natives.
 */
public interface LogSink {
  /** Starts the underlying log recorder; called by {@link Logging#startLogging(boolean)}. */
  void start();

  /** Stops the underlying log recorder; called by {@link Logging#stopLogging()}. */
  void stop();

  /**
   * Records a WPILib struct value at the current timestamp.
   *
   * @param <T> struct value type
   * @param path slash-delimited signal path
   * @param struct WPILib struct serializer for {@code T}
   * @param value value to record
   */
  <T> void writeStruct(String path, Struct<T> struct, T value);

  /**
   * Records a WPILib struct value backdated by {@code latencySeconds}.
   *
   * @param <T> struct value type
   * @param path slash-delimited signal path
   * @param struct WPILib struct serializer for {@code T}
   * @param value value to record
   * @param latencySeconds age of the sample in seconds
   */
  <T> void writeStruct(String path, Struct<T> struct, T value, double latencySeconds);

  /**
   * Records an array of WPILib struct values at the current timestamp.
   *
   * @param <T> struct element type
   * @param path slash-delimited signal path
   * @param struct WPILib struct serializer for {@code T}
   * @param values array of values to record
   */
  <T> void writeStructArray(String path, Struct<T> struct, T[] values);

  /**
   * Records a WPILib {@link Measure} together with its unit metadata.
   *
   * @param path slash-delimited signal path
   * @param value measurement to record
   */
  void writeValue(String path, Measure<?> value);

  /**
   * Records a scalar double with an explicit unit label.
   *
   * @param path slash-delimited signal path
   * @param value numeric value to record
   * @param unit unit label (e.g. {@code "m/s"}, {@code "V"}, or {@code ""})
   */
  void writeDouble(String path, double value, String unit);

  /**
   * Records a boolean value.
   *
   * @param path slash-delimited signal path
   * @param value boolean value to record
   */
  void writeBoolean(String path, boolean value);

  /**
   * Records a string value.
   *
   * @param path slash-delimited signal path
   * @param value string value to record
   */
  void writeString(String path, String value);
}
