// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Entry-point helpers for publishing live tunables under {@code /Tunables}. */
public final class Tunables {
  private Tunables() {}

  /**
   * Publishes a {@link ComplexTunable} object at {@code path}.
   *
   * @param path root path (e.g. {@code "/Swerve/Chassis/PoseEstimator"})
   * @param tunable object to publish
   * @return {@code true} when published
   */
  public static boolean publish(String path, ComplexTunable tunable) {
    return TunableRegistry.publishComplex(path, tunable);
  }

  /**
   * Creates and registers a standalone live-tunable double at {@code path}.
   *
   * @param path tunable path (e.g. {@code "/LaunchCommand/HubShooterMulti"})
   * @param defaultValue initial value
   * @return live {@link TunableDouble} handle
   */
  public static TunableDouble addDouble(String path, double defaultValue) {
    String norm = TunableRegistry.normalizePath(path);
    TunableDouble handle = new TunableDouble(norm, defaultValue);
    TunableRegistry.registerDouble(
        norm,
        handle,
        handle::get,
        handle::setFromBackend,
        TunableConfig.of(TunableOption.GET_ON_CHANGE));
    return handle;
  }
}
