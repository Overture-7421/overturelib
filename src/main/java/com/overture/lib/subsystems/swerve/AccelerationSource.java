// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.sensors.OverPigeon;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.BuiltInAccelerometer;
import edu.wpi.first.wpilibj.RobotBase;
import java.util.Objects;

/**
 * Pluggable source of gravity-compensated robot-frame planar linear acceleration (+X forward, +Y
 * left, in {@code m/s^2}).
 *
 * <p>{@link #auto(OverPigeon)} uses {@link OverPigeon} on real hardware and falls back to {@link
 * BuiltInAccelerometer} (or {@code (NaN, NaN)} when unmapped) in simulation, where CTRE's Pigeon 2
 * simulator does not model linear acceleration.
 */
@FunctionalInterface
public interface AccelerationSource {
  /**
   * Returns robot-frame planar linear acceleration {@code (ax, ay)} in {@code m/s^2}.
   *
   * @return planar linear acceleration, or {@code (NaN, NaN)} when unavailable
   */
  Translation2d getLinearAccelerationMetersPerSecondSquared();

  /**
   * Reads acceleration from an {@link OverPigeon} in a single batched CAN refresh.
   *
   * @param pigeon Pigeon 2 device
   * @return Pigeon-backed acceleration source
   */
  static AccelerationSource fromPigeon(OverPigeon pigeon) {
    Objects.requireNonNull(pigeon, "pigeon");
    return pigeon::getLinearAccelerationMetersPerSecondSquared;
  }

  /**
   * Reads gravity-compensated planar acceleration from {@link BuiltInAccelerometer} (in {@code g}),
   * returning {@code (NaN, NaN)} when unmapped in simulation ({@code (0, 0, 0)}).
   *
   * @param accelerometer built-in 3-axis accelerometer reporting proper acceleration in {@code g}
   * @param pigeon optional Pigeon 2 supplying roll/pitch for tilt gravity subtraction (nullable)
   * @return accelerometer-backed source
   */
  static AccelerationSource fromBuiltInAccelerometer(
      BuiltInAccelerometer accelerometer, OverPigeon pigeon) {
    Objects.requireNonNull(accelerometer, "accelerometer");
    boolean[] live = {false};
    return () -> {
      double axG = accelerometer.getX();
      double ayG = accelerometer.getY();
      double azG = accelerometer.getZ();
      if (!live[0]) {
        if (Math.abs(axG) > 1e-6 || Math.abs(ayG) > 1e-6 || Math.abs(azG) > 0.1) {
          live[0] = true;
        } else {
          return new Translation2d(Double.NaN, Double.NaN);
        }
      }
      double g = OverPigeon.kStandardGravityMetersPerSecondSquared;
      double ax = axG * g;
      double ay = ayG * g;
      double az = azG * g;
      double normSq = ax * ax + ay * ay + az * az;
      if (!Double.isFinite(normSq) || normSq < 1.0) {
        return new Translation2d(Double.NaN, Double.NaN);
      }
      double roll =
          pigeon != null ? Units.degreesToRadians(pigeon.getRoll().getValueAsDouble()) : 0.0;
      double pitch =
          pigeon != null ? Units.degreesToRadians(pigeon.getPitch().getValueAsDouble()) : 0.0;
      double gravityBodyX = -g * Math.sin(pitch);
      double gravityBodyY = g * Math.cos(pitch) * Math.sin(roll);
      return new Translation2d(ax - gravityBodyX, ay - gravityBodyY);
    };
  }

  /**
   * Uses {@link OverPigeon} on real hardware and {@link BuiltInAccelerometer} in simulation.
   *
   * @param pigeon Pigeon 2 device
   * @return environment-appropriate acceleration source
   */
  static AccelerationSource auto(OverPigeon pigeon) {
    Objects.requireNonNull(pigeon, "pigeon");
    if (RobotBase.isSimulation()) {
      return fromBuiltInAccelerometer(new BuiltInAccelerometer(), pigeon);
    }
    return fromPigeon(pigeon);
  }

  /**
   * Disabled source returning {@code (NaN, NaN)} (degrades estimator gracefully to wheel/gyro).
   *
   * @return unavailable acceleration source
   */
  static AccelerationSource unavailable() {
    return () -> new Translation2d(Double.NaN, Double.NaN);
  }
}
