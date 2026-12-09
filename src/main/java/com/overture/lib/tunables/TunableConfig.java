// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

import java.util.EnumSet;
import java.util.Objects;

/** Configuration flags attached to a published tunable entry. */
public final class TunableConfig {
  private static final TunableConfig kDefault =
      new TunableConfig(EnumSet.noneOf(TunableOption.class));

  private final EnumSet<TunableOption> options;

  /** Internal constructor wrapping an option set. */
  private TunableConfig(EnumSet<TunableOption> options) {
    this.options = options;
  }

  /**
   * Builds a {@link TunableConfig} with the given synchronization options. Pass this to {@link
   * TunableTable} publish calls (for example, {@code TunableConfig.of(TunableOption.GET_ON_CHANGE)}
   * for writable settings, or {@code IMMUTABLE, ALWAYS_GET} for read-only live readouts).
   *
   * @param opts options to enable
   * @return immutable config
   */
  public static TunableConfig of(TunableOption... opts) {
    if (opts == null || opts.length == 0) {
      return kDefault;
    }
    EnumSet<TunableOption> set = EnumSet.noneOf(TunableOption.class);
    for (TunableOption opt : opts) {
      set.add(Objects.requireNonNull(opt, "opt"));
    }
    return new TunableConfig(set);
  }

  /**
   * Returns whether this config enables {@code option}. Used by {@link Tunables} and custom {@link
   * TunableBackend} implementations.
   *
   * @param option option to check
   * @return {@code true} if enabled
   */
  public boolean hasOption(TunableOption option) {
    return options.contains(option);
  }

  /**
   * Returns whether dashboard clients are allowed to mutate this entry. Used by {@link Tunables}
   * and backends to ignore writes on read-only telemetry entries.
   *
   * @return {@code false} when {@link TunableOption#IMMUTABLE} is set
   */
  public boolean isMutable() {
    return !options.contains(TunableOption.IMMUTABLE);
  }
}
