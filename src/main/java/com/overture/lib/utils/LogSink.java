// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.units.Measure;
import edu.wpi.first.util.struct.Struct;

/**
 * Local-substitutable log sink seam behind {@link Logging}.
 *
 * <p>Production code routes through Phoenix {@link com.ctre.phoenix6.SignalLogger}; JUnit tests can
 * install an in-memory adapter via {@link Logging#registerSink(LogSink)} without requiring Phoenix
 * desktop natives.
 */
public interface LogSink {
  void start();

  void stop();

  <T> void writeStruct(String path, Struct<T> struct, T value);

  <T> void writeStruct(String path, Struct<T> struct, T value, double latencySeconds);

  <T> void writeStructArray(String path, Struct<T> struct, T[] values);

  void writeValue(String path, Measure<?> value);

  void writeDouble(String path, double value, String unit);

  void writeBoolean(String path, boolean value);

  void writeString(String path, String value);
}
