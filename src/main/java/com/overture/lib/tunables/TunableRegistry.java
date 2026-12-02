// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.IntegerEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntConsumer;
import java.util.function.IntSupplier;

/** Central registry synchronizing published tunables with NetworkTables (or a test backend). */
public final class TunableRegistry {
  private abstract static class BoundEntry {
    final String path;
    final Object owner;
    final TunableConfig config;
    boolean dirty = false;

    BoundEntry(String path, Object owner, TunableConfig config) {
      this.path = path;
      this.owner = owner;
      this.config = config;
    }

    abstract void sync();

    abstract void close();
  }

  private static final class DoubleBoundEntry extends BoundEntry {
    final DoubleSupplier getter;
    final DoubleConsumer setter;
    final TunableBackend.DoubleHandle handle;

    DoubleBoundEntry(
        String path,
        Object owner,
        TunableConfig config,
        DoubleSupplier getter,
        DoubleConsumer setter,
        TunableBackend.DoubleHandle handle) {
      super(path, owner, config);
      this.getter = getter;
      this.setter = setter;
      this.handle = handle;
    }

    @Override
    void sync() {
      Double incoming = handle.pollUpdate();
      if (incoming != null) {
        if (config.isMutable() && setter != null) {
          setter.accept(incoming);
        }
        handle.publish(getter.getAsDouble());
        dirty = false;
        return;
      }
      if (dirty || config.hasOption(TunableOption.ALWAYS_GET)) {
        handle.publish(getter.getAsDouble());
        dirty = false;
      }
    }

    @Override
    void close() {
      handle.close();
    }
  }

  private static final class BooleanBoundEntry extends BoundEntry {
    final BooleanSupplier getter;
    final BooleanConsumer setter;
    final TunableBackend.BooleanHandle handle;

    BooleanBoundEntry(
        String path,
        Object owner,
        TunableConfig config,
        BooleanSupplier getter,
        BooleanConsumer setter,
        TunableBackend.BooleanHandle handle) {
      super(path, owner, config);
      this.getter = getter;
      this.setter = setter;
      this.handle = handle;
    }

    @Override
    void sync() {
      Boolean incoming = handle.pollUpdate();
      if (incoming != null) {
        if (config.isMutable() && setter != null) {
          setter.accept(incoming);
        }
        if (config.hasOption(TunableOption.ROBUST) || !config.isMutable()) {
          handle.publish(getter.getAsBoolean());
        } else {
          handle.publish(getter.getAsBoolean());
        }
        dirty = false;
        return;
      }
      if (dirty || config.hasOption(TunableOption.ALWAYS_GET)) {
        handle.publish(getter.getAsBoolean());
        dirty = false;
      }
    }

    @Override
    void close() {
      handle.close();
    }
  }

  private static final class IntBoundEntry extends BoundEntry {
    final IntSupplier getter;
    final IntConsumer setter;
    final TunableBackend.IntHandle handle;

    IntBoundEntry(
        String path,
        Object owner,
        TunableConfig config,
        IntSupplier getter,
        IntConsumer setter,
        TunableBackend.IntHandle handle) {
      super(path, owner, config);
      this.getter = getter;
      this.setter = setter;
      this.handle = handle;
    }

    @Override
    void sync() {
      Integer incoming = handle.pollUpdate();
      if (incoming != null) {
        if (config.isMutable() && setter != null) {
          setter.accept(incoming);
        }
        handle.publish(getter.getAsInt());
        dirty = false;
        return;
      }
      if (dirty || config.hasOption(TunableOption.ALWAYS_GET)) {
        handle.publish(getter.getAsInt());
        dirty = false;
      }
    }

    @Override
    void close() {
      handle.close();
    }
  }

  private static final class NtBackend implements TunableBackend {
    private final NetworkTable rootTable = NetworkTableInstance.getDefault().getTable("Tunables");

    private String stripLeadingSlash(String path) {
      return path.startsWith("/") ? path.substring(1) : path;
    }

    @Override
    public DoubleHandle createDouble(String fullPath, double initialValue, TunableConfig config) {
      DoubleEntry entry =
          rootTable.getDoubleTopic(stripLeadingSlash(fullPath)).getEntry(initialValue);
      entry.set(initialValue);
      entry.readQueueValues();
      return new DoubleHandle() {
        @Override
        public void publish(double value) {
          entry.set(value);
          entry.readQueueValues();
        }

        @Override
        public Double pollUpdate() {
          double[] queue = entry.readQueueValues();
          return queue.length > 0 ? queue[queue.length - 1] : null;
        }

        @Override
        public void close() {
          entry.close();
        }
      };
    }

    @Override
    public BooleanHandle createBoolean(
        String fullPath, boolean initialValue, TunableConfig config) {
      BooleanEntry entry =
          rootTable.getBooleanTopic(stripLeadingSlash(fullPath)).getEntry(initialValue);
      entry.set(initialValue);
      entry.readQueueValues();
      return new BooleanHandle() {
        @Override
        public void publish(boolean value) {
          entry.set(value);
          entry.readQueueValues();
        }

        @Override
        public Boolean pollUpdate() {
          boolean[] queue = entry.readQueueValues();
          return queue.length > 0 ? queue[queue.length - 1] : null;
        }

        @Override
        public void close() {
          entry.close();
        }
      };
    }

    @Override
    public IntHandle createInt(String fullPath, int initialValue, TunableConfig config) {
      IntegerEntry entry =
          rootTable.getIntegerTopic(stripLeadingSlash(fullPath)).getEntry(initialValue);
      entry.set(initialValue);
      entry.readQueueValues();
      return new IntHandle() {
        @Override
        public void publish(int value) {
          entry.set(value);
          entry.readQueueValues();
        }

        @Override
        public Integer pollUpdate() {
          long[] queue = entry.readQueueValues();
          return queue.length > 0 ? (int) queue[queue.length - 1] : null;
        }

        @Override
        public void close() {
          entry.close();
        }
      };
    }
  }

  private static TunableBackend activeBackend = new NtBackend();
  private static final Map<String, BoundEntry> entriesByPath = new LinkedHashMap<>();
  private static final Map<Object, String> rootPathByOwner = new IdentityHashMap<>();

  private TunableRegistry() {}

  static String normalizePath(String path) {
    Objects.requireNonNull(path, "path");
    String trimmed = path.trim();
    if (trimmed.isEmpty()) {
      return "/";
    }
    String withSlash = trimmed.startsWith("/") ? trimmed : "/" + trimmed;
    while (withSlash.length() > 1 && withSlash.endsWith("/")) {
      withSlash = withSlash.substring(0, withSlash.length() - 1);
    }
    return withSlash;
  }

  static String joinPath(String parent, String child) {
    String p = normalizePath(parent);
    String c = child.startsWith("/") ? child.substring(1) : child;
    return "/".equals(p) ? "/" + c : p + "/" + c;
  }

  /**
   * Registers a custom backend (used by unit tests).
   *
   * @param prefix ignored root prefix (kept for WPILib 2027 signature parity)
   * @param backend backend implementation
   */
  public static synchronized void registerBackend(String prefix, TunableBackend backend) {
    activeBackend = Objects.requireNonNull(backend, "backend");
  }

  /** Clears all registered tunables and restores the default NetworkTables backend. */
  public static synchronized void reset() {
    for (BoundEntry entry : entriesByPath.values()) {
      entry.close();
    }
    entriesByPath.clear();
    rootPathByOwner.clear();
    activeBackend.close();
    activeBackend = new NtBackend();
  }

  /** Polls all registered tunable backends and synchronizes Java state. */
  public static synchronized void update() {
    List<BoundEntry> snapshot = new ArrayList<>(entriesByPath.values());
    for (int i = 0; i < snapshot.size(); i++) {
      snapshot.get(i).sync();
    }
  }

  /**
   * Removes all entries registered at or beneath {@code pathPrefix}.
   *
   * @param pathPrefix root path to remove
   */
  public static synchronized void remove(String pathPrefix) {
    String norm = normalizePath(pathPrefix);
    String subPrefix = norm + "/";
    Iterator<Map.Entry<String, BoundEntry>> it = entriesByPath.entrySet().iterator();
    while (it.hasNext()) {
      Map.Entry<String, BoundEntry> e = it.next();
      if (e.getKey().equals(norm) || e.getKey().startsWith(subPrefix)) {
        e.getValue().close();
        it.remove();
      }
    }
    rootPathByOwner.values().removeIf(r -> r.equals(norm) || r.startsWith(subPrefix));
  }

  /**
   * Removes all entries registered by {@code owner}.
   *
   * @param owner published {@link ComplexTunable} instance
   */
  public static synchronized void remove(Object owner) {
    if (owner == null) {
      return;
    }
    rootPathByOwner.remove(owner);
    Iterator<Map.Entry<String, BoundEntry>> it = entriesByPath.entrySet().iterator();
    while (it.hasNext()) {
      BoundEntry entry = it.next().getValue();
      if (entry.owner == owner) {
        entry.close();
        it.remove();
      }
    }
  }

  static synchronized void markPathChanged(String path) {
    BoundEntry entry = entriesByPath.get(normalizePath(path));
    if (entry != null) {
      entry.dirty = true;
    }
  }

  static synchronized void markChildChanged(Object owner, String relativeKey) {
    String root = rootPathByOwner.get(owner);
    if (root != null && relativeKey != null) {
      markPathChanged(joinPath(root, relativeKey));
    }
  }

  static synchronized boolean publishComplex(String rootPath, ComplexTunable tunable) {
    Objects.requireNonNull(tunable, "tunable");
    String normRoot = normalizePath(rootPath);
    remove(normRoot);
    rootPathByOwner.put(tunable, normRoot);
    TunableTable rootTable = createTable(normRoot, tunable);
    tunable.publishTunable(rootTable);
    return true;
  }

  static synchronized void registerDouble(
      String fullPath,
      Object owner,
      DoubleSupplier getter,
      DoubleConsumer setter,
      TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    BoundEntry prev = entriesByPath.remove(norm);
    if (prev != null) {
      prev.close();
    }
    TunableBackend.DoubleHandle handle =
        activeBackend.createDouble(norm, getter.getAsDouble(), cfg);
    entriesByPath.put(norm, new DoubleBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  static synchronized void registerBoolean(
      String fullPath,
      Object owner,
      BooleanSupplier getter,
      BooleanConsumer setter,
      TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    BoundEntry prev = entriesByPath.remove(norm);
    if (prev != null) {
      prev.close();
    }
    TunableBackend.BooleanHandle handle =
        activeBackend.createBoolean(norm, getter.getAsBoolean(), cfg);
    entriesByPath.put(norm, new BooleanBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  static synchronized void registerInt(
      String fullPath, Object owner, IntSupplier getter, IntConsumer setter, TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    BoundEntry prev = entriesByPath.remove(norm);
    if (prev != null) {
      prev.close();
    }
    TunableBackend.IntHandle handle = activeBackend.createInt(norm, getter.getAsInt(), cfg);
    entriesByPath.put(norm, new IntBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  private static TunableTable createTable(String tablePath, Object owner) {
    return new TunableTable() {
      @Override
      public TunableTable getTable(String subPath) {
        return createTable(joinPath(tablePath, Objects.requireNonNull(subPath, "subPath")), owner);
      }

      @Override
      public void publishDouble(
          String key, DoubleSupplier getter, DoubleConsumer setter, TunableConfig config) {
        registerDouble(
            joinPath(tablePath, Objects.requireNonNull(key, "key")),
            owner,
            Objects.requireNonNull(getter, "getter"),
            setter,
            config != null ? config : TunableConfig.of());
      }

      @Override
      public void publishBoolean(
          String key, BooleanSupplier getter, BooleanConsumer setter, TunableConfig config) {
        registerBoolean(
            joinPath(tablePath, Objects.requireNonNull(key, "key")),
            owner,
            Objects.requireNonNull(getter, "getter"),
            setter,
            config != null ? config : TunableConfig.of());
      }

      @Override
      public void publishInt(
          String key, IntSupplier getter, IntConsumer setter, TunableConfig config) {
        registerInt(
            joinPath(tablePath, Objects.requireNonNull(key, "key")),
            owner,
            Objects.requireNonNull(getter, "getter"),
            setter,
            config != null ? config : TunableConfig.of());
      }
    };
  }
}
