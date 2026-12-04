// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.sensors.OverPigeon;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;

/**
 * Pluggable source of gravity-compensated robot-frame planar linear acceleration (+X forward, +Y
 * left, in {@code m/s^2}).
 *
 * <p>{@link #auto(OverPigeon)} delegates directly to {@link OverPigeon}, which reads Pigeon 2 CAN
 * signals on real hardware and receives simulated chassis acceleration on its companion HAL
 * SimDevice in simulation.
 */
@FunctionalInterface
public interface AccelerationSource {
  /** Returns robot-frame planar linear acceleration {@code (ax, ay)} in {@code m/s^2}. */
  Translation2d getLinearAccelerationMetersPerSecondSquared();

  /** Reads acceleration from an {@link OverPigeon} in a single batched refresh. */
  static AccelerationSource fromPigeon(OverPigeon pigeon) {
    Objects.requireNonNull(pigeon, "pigeon");
    return pigeon::getLinearAccelerationMetersPerSecondSquared;
  }

  /** Uses {@link OverPigeon} on both real hardware and simulation. */
  static AccelerationSource auto(OverPigeon pigeon) {
    return fromPigeon(pigeon);
  }

  /** Disabled source returning {@code (NaN, NaN)} (degrades estimator gracefully). */
  static AccelerationSource unavailable() {
    return () -> new Translation2d(Double.NaN, Double.NaN);
  }
}
