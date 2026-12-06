// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.units.Measure;
import edu.wpi.first.util.struct.Struct;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/** In-memory {@link LogSink} adapter for hardware-free JUnit tests. */
public final class MockLogSink implements LogSink {
  public final Map<String, Object> structs = new ConcurrentHashMap<>();
  public final Map<String, Double> structLatencies = new ConcurrentHashMap<>();
  public final Map<String, Object[]> structArrays = new ConcurrentHashMap<>();
  public final Map<String, Measure<?>> measures = new ConcurrentHashMap<>();
  public final Map<String, Double> doubles = new ConcurrentHashMap<>();
  public final Map<String, String> doubleUnits = new ConcurrentHashMap<>();
  public final Map<String, Boolean> booleans = new ConcurrentHashMap<>();
  public final Map<String, String> strings = new ConcurrentHashMap<>();
  public boolean started = false;

  @Override
  public void start() {
    started = true;
  }

  @Override
  public void stop() {
    started = false;
  }

  @Override
  public <T> void writeStruct(String path, Struct<T> struct, T value) {
    structs.put(path, value);
  }

  @Override
  public <T> void writeStruct(String path, Struct<T> struct, T value, double latencySeconds) {
    structs.put(path, value);
    structLatencies.put(path, latencySeconds);
  }

  @Override
  public <T> void writeStructArray(String path, Struct<T> struct, T[] values) {
    structArrays.put(path, values);
  }

  @Override
  public void writeValue(String path, Measure<?> value) {
    measures.put(path, value);
  }

  @Override
  public void writeDouble(String path, double value, String unit) {
    doubles.put(path, value);
    doubleUnits.put(path, unit);
  }

  @Override
  public void writeBoolean(String path, boolean value) {
    booleans.put(path, value);
  }

  @Override
  public void writeString(String path, String value) {
    strings.put(path, value);
  }

  public void clear() {
    structs.clear();
    structLatencies.clear();
    structArrays.clear();
    measures.clear();
    doubles.clear();
    doubleUnits.clear();
    booleans.clear();
    strings.clear();
    started = false;
  }
}
