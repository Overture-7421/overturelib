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

/**
 * Central entry point for publishing and synchronizing live tunables under {@code /Tunables}.
 *
 * <p>Robot code calls {@link #publish(String, ComplexTunable)} or {@link #addDouble(String,
 * double)} once during initialization, and {@link com.overture.lib.robots.OvertureLoop#run()} calls
 * {@link #update()} once per period to synchronize dashboard edits with Java state. Tests can swap
 * out NetworkTables via {@link #registerBackend(String, TunableBackend)} and {@link #reset()}.
 */
public final class Tunables {
  private static TunableBackend activeBackend = new NtBackend();
  private static final Map<String, BoundEntry> entriesByPath = new LinkedHashMap<>();
  private static final Map<Object, String> rootPathByOwner = new IdentityHashMap<>();

  /** Utility class; not instantiable. */
  private Tunables() {}

  /**
   * Publishes a {@link ComplexTunable} object at {@code path} under {@code /Tunables}, replacing
   * any prior entries under that root path. Call once during subsystem construction to expose
   * structured tuning knobs to the dashboard.
   *
   * @param path root path (e.g. {@code "/Swerve/Chassis/PoseEstimator"})
   * @param tunable object to publish
   * @return {@code true} when published
   */
  public static synchronized boolean publish(String path, ComplexTunable tunable) {
    Objects.requireNonNull(tunable, "tunable");
    String normRoot = normalizePath(path);
    remove(normRoot);
    rootPathByOwner.put(tunable, normRoot);
    TunableTable rootTable = createTable(normRoot, tunable);
    tunable.publishTunable(rootTable);
    return true;
  }

  /**
   * Creates and registers a standalone live-tunable double at {@code path} under {@code /Tunables}.
   * Use this in subsystems or commands for quick single-number tuning knobs (such as shooter speed
   * offsets, hood trims, or delay timings) during practice.
   *
   * @param path tunable path (e.g. {@code "/LaunchCommand/HubShooterMulti"})
   * @param defaultValue initial value
   * @return live {@link TunableDouble} handle
   */
  public static synchronized TunableDouble addDouble(String path, double defaultValue) {
    String norm = normalizePath(path);
    TunableDouble handle = new TunableDouble(norm, defaultValue);
    registerDouble(
        norm,
        handle,
        handle::get,
        handle::setFromBackend,
        TunableConfig.of(TunableOption.GET_ON_CHANGE));
    return handle;
  }

  /**
   * Polls all registered tunable entries and synchronizes Java state with the active backend.
   * Called automatically at the start of every tick by {@link
   * com.overture.lib.robots.OvertureLoop#run()}.
   */
  public static synchronized void update() {
    List<BoundEntry> snapshot = new ArrayList<>(entriesByPath.values());
    for (int i = 0; i < snapshot.size(); i++) {
      snapshot.get(i).sync();
    }
  }

  /**
   * Removes all entries registered at or beneath {@code pathPrefix}. Use during cleanup or when
   * replacing a group of tunables under a path.
   *
   * @param pathPrefix root path to remove
   */
  public static synchronized void remove(String pathPrefix) {
    String norm = normalizePath(pathPrefix);
    String subPrefix = norm + "/";
    Iterator<Map.Entry<String, BoundEntry>> it = entriesByPath.entrySet().iterator();
    while (it.hasNext()) {
      Map.Entry<String, BoundEntry> entry = it.next();
      if (entry.getKey().equals(norm) || entry.getKey().startsWith(subPrefix)) {
        entry.getValue().close();
        it.remove();
      }
    }
    rootPathByOwner.values().removeIf(root -> root.equals(norm) || root.startsWith(subPrefix));
  }

  /**
   * Removes all entries registered by {@code owner}. Call from a {@link ComplexTunable}'s {@code
   * close()} method during teardown.
   *
   * @param owner published {@link ComplexTunable} or {@link TunableDouble} instance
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

  /**
   * Registers a custom backend (for example, an in-memory map in JUnit tests so tests run without
   * NetworkTables). Pair with {@link #reset()} in test teardown.
   *
   * @param prefix ignored root prefix (kept for WPILib 2027 parity)
   * @param backend backend implementation
   */
  public static synchronized void registerBackend(String prefix, TunableBackend backend) {
    activeBackend = Objects.requireNonNull(backend, "backend");
  }

  /**
   * Clears all registered tunables and restores the default NetworkTables backend. Call in unit
   * test teardown to keep tests isolated.
   */
  public static synchronized void reset() {
    for (BoundEntry entry : entriesByPath.values()) {
      entry.close();
    }
    entriesByPath.clear();
    rootPathByOwner.clear();
    activeBackend.close();
    activeBackend = new NtBackend();
  }

  /** Normalizes a tunable path to a leading-slash, non-trailing-slash form. */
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

  /** Joins a parent and child tunable path segment cleanly. */
  static String joinPath(String parent, String child) {
    String p = normalizePath(parent);
    String c = child.startsWith("/") ? child.substring(1) : child;
    return "/".equals(p) ? "/" + c : p + "/" + c;
  }

  /** Marks an entry dirty so its updated Java value is pushed on the next {@link #update()}. */
  static synchronized void markPathChanged(String path) {
    BoundEntry entry = entriesByPath.get(normalizePath(path));
    if (entry != null) {
      entry.dirty = true;
    }
  }

  /** Marks a child key belonging to {@code owner} dirty for dashboard push. */
  static synchronized void markChildChanged(Object owner, String relativeKey) {
    String root = rootPathByOwner.get(owner);
    if (root != null && relativeKey != null) {
      markPathChanged(joinPath(root, relativeKey));
    }
  }

  /** Registers or replaces a bound double entry at {@code fullPath}. */
  private static void registerDouble(
      String fullPath,
      Object owner,
      DoubleSupplier getter,
      DoubleConsumer setter,
      TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    closeIfPresent(norm);
    TunableBackend.DoubleHandle handle =
        activeBackend.createDouble(norm, getter.getAsDouble(), cfg);
    entriesByPath.put(norm, new DoubleBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  /** Registers or replaces a bound boolean entry at {@code fullPath}. */
  private static void registerBoolean(
      String fullPath,
      Object owner,
      BooleanSupplier getter,
      BooleanConsumer setter,
      TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    closeIfPresent(norm);
    TunableBackend.BooleanHandle handle =
        activeBackend.createBoolean(norm, getter.getAsBoolean(), cfg);
    entriesByPath.put(norm, new BooleanBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  /** Registers or replaces a bound integer entry at {@code fullPath}. */
  private static void registerInt(
      String fullPath, Object owner, IntSupplier getter, IntConsumer setter, TunableConfig cfg) {
    String norm = normalizePath(fullPath);
    closeIfPresent(norm);
    TunableBackend.IntHandle handle = activeBackend.createInt(norm, getter.getAsInt(), cfg);
    entriesByPath.put(norm, new IntBoundEntry(norm, owner, cfg, getter, setter, handle));
  }

  /** Closes and removes any existing entry bound at {@code normalizedPath}. */
  private static void closeIfPresent(String normalizedPath) {
    BoundEntry previous = entriesByPath.remove(normalizedPath);
    if (previous != null) {
      previous.close();
    }
  }

  /** Creates a scoped {@link TunableTable} rooted at {@code tablePath} for {@code owner}. */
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

  /* -------------------- Internal entry bindings and default NT backend -------------------- */

  /** Base class for typed live-tunable entries managed by {@link Tunables}. */
  private abstract static class BoundEntry {
    final String path;
    final Object owner;
    final TunableConfig config;
    boolean dirty = false;

    /** Constructs a bound entry owned by {@code owner} at {@code path}. */
    BoundEntry(String path, Object owner, TunableConfig config) {
      this.path = path;
      this.owner = owner;
      this.config = config;
    }

    /** Synchronizes this entry between backend updates and Java state. */
    abstract void sync();

    /** Releases the underlying backend topic handle. */
    abstract void close();
  }

  /** Double-valued bound tunable entry backed by {@link TunableBackend.DoubleHandle}. */
  private static final class DoubleBoundEntry extends BoundEntry {
    final DoubleSupplier getter;
    final DoubleConsumer setter;
    final TunableBackend.DoubleHandle handle;

    /** Constructs a double-valued bound tunable entry. */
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

  /** Boolean-valued bound tunable entry backed by {@link TunableBackend.BooleanHandle}. */
  private static final class BooleanBoundEntry extends BoundEntry {
    final BooleanSupplier getter;
    final BooleanConsumer setter;
    final TunableBackend.BooleanHandle handle;

    /** Constructs a boolean-valued bound tunable entry. */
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
        handle.publish(getter.getAsBoolean());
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

  /** Integer-valued bound tunable entry backed by {@link TunableBackend.IntHandle}. */
  private static final class IntBoundEntry extends BoundEntry {
    final IntSupplier getter;
    final IntConsumer setter;
    final TunableBackend.IntHandle handle;

    /** Constructs an integer-valued bound tunable entry. */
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

  /** Default NetworkTables 4 {@link TunableBackend} publishing under {@code /Tunables}. */
  private static final class NtBackend implements TunableBackend {
    private final NetworkTable rootTable = NetworkTableInstance.getDefault().getTable("Tunables");

    /** Removes a single leading slash so keys publish cleanly under {@code /Tunables}. */
    private static String stripLeadingSlash(String path) {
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
}
