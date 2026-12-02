// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

import java.util.LinkedHashMap;
import java.util.Map;

/** In-memory {@link TunableBackend} for deterministic unit testing without NetworkTables. */
public final class MockTunableBackend implements TunableBackend {
  public static final class EntryRecord {
    private final TunableConfig config;
    Object currentValue;
    Object pendingExternalWrite;

    EntryRecord(TunableConfig config, Object initial) {
      this.config = config;
      this.currentValue = initial;
    }

    public TunableConfig getConfig() {
      return config;
    }
  }

  private final Map<String, EntryRecord> entries = new LinkedHashMap<>();

  public EntryRecord getTunable(String path) {
    return entries.get(TunableRegistry.normalizePath(path));
  }

  public double getDouble(String path) {
    EntryRecord r = getTunable(path);
    if (r == null || !(r.currentValue instanceof Double d)) {
      throw new IllegalArgumentException("No double tunable at " + path);
    }
    return d;
  }

  public boolean getBoolean(String path) {
    EntryRecord r = getTunable(path);
    if (r == null || !(r.currentValue instanceof Boolean b)) {
      throw new IllegalArgumentException("No boolean tunable at " + path);
    }
    return b;
  }

  public int getInteger(String path) {
    EntryRecord r = getTunable(path);
    if (r == null || !(r.currentValue instanceof Integer i)) {
      throw new IllegalArgumentException("No int tunable at " + path);
    }
    return i;
  }

  public void setDouble(String path, double value) {
    EntryRecord r = getTunable(path);
    if (r == null) {
      throw new IllegalArgumentException("No tunable at " + path);
    }
    r.pendingExternalWrite = value;
  }

  public void setBoolean(String path, boolean value) {
    EntryRecord r = getTunable(path);
    if (r == null) {
      throw new IllegalArgumentException("No tunable at " + path);
    }
    r.pendingExternalWrite = value;
  }

  public void setInt(String path, int value) {
    EntryRecord r = getTunable(path);
    if (r == null) {
      throw new IllegalArgumentException("No tunable at " + path);
    }
    r.pendingExternalWrite = value;
  }

  @Override
  public DoubleHandle createDouble(String fullPath, double initialValue, TunableConfig config) {
    String norm = TunableRegistry.normalizePath(fullPath);
    EntryRecord rec = new EntryRecord(config, initialValue);
    entries.put(norm, rec);
    return new DoubleHandle() {
      @Override
      public void publish(double value) {
        rec.currentValue = value;
      }

      @Override
      public Double pollUpdate() {
        Object pending = rec.pendingExternalWrite;
        rec.pendingExternalWrite = null;
        return (Double) pending;
      }

      @Override
      public void close() {
        entries.remove(norm, rec);
      }
    };
  }

  @Override
  public BooleanHandle createBoolean(String fullPath, boolean initialValue, TunableConfig config) {
    String norm = TunableRegistry.normalizePath(fullPath);
    EntryRecord rec = new EntryRecord(config, initialValue);
    entries.put(norm, rec);
    return new BooleanHandle() {
      @Override
      public void publish(boolean value) {
        rec.currentValue = value;
      }

      @Override
      public Boolean pollUpdate() {
        Object pending = rec.pendingExternalWrite;
        rec.pendingExternalWrite = null;
        return (Boolean) pending;
      }

      @Override
      public void close() {
        entries.remove(norm, rec);
      }
    };
  }

  @Override
  public IntHandle createInt(String fullPath, int initialValue, TunableConfig config) {
    String norm = TunableRegistry.normalizePath(fullPath);
    EntryRecord rec = new EntryRecord(config, initialValue);
    entries.put(norm, rec);
    return new IntHandle() {
      @Override
      public void publish(int value) {
        rec.currentValue = value;
      }

      @Override
      public Integer pollUpdate() {
        Object pending = rec.pendingExternalWrite;
        rec.pendingExternalWrite = null;
        return (Integer) pending;
      }

      @Override
      public void close() {
        entries.remove(norm, rec);
      }
    };
  }
}
