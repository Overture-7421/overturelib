// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.sensors.OverPigeon;
import java.util.Objects;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Translation2d;

/**
 * Pluggable source of gravity-compensated robot-frame planar linear acceleration (+X forward, +Y
 * left, in {@code m/s^2}).
 *
 * <p>{@link #auto(OverPigeon)} uses {@link OverPigeon} on real hardware and falls back to WPILib
 * 2027's {@link OnboardIMU} in simulation (where CTRE's Pigeon 2 simulator does not model linear
 * acceleration), so slip-aware pose estimation and collision detection work out of the box in both
 * environments.
 */
@FunctionalInterface
public interface AccelerationSource {
  /** Returns robot-frame planar linear acceleration {@code (ax, ay)} in {@code m/s^2}. */
  Translation2d getLinearAccelerationMetersPerSecondSquared();

  /** Reads acceleration from an {@link OverPigeon} in a single batched CAN refresh. */
  static AccelerationSource fromPigeon(OverPigeon pigeon) {
    Objects.requireNonNull(pigeon, "pigeon");
    return pigeon::getLinearAccelerationMetersPerSecondSquared;
  }

  /** Reads acceleration from WPILib 2027's built-in {@link OnboardIMU}. */
  static AccelerationSource fromOnboardImu(OnboardIMU imu) {
    Objects.requireNonNull(imu, "imu");
    return () -> new Translation2d(imu.getAccelX(), imu.getAccelY());
  }

  /** Uses {@link OverPigeon} on real hardware and {@link OnboardIMU} (flat) in simulation. */
  static AccelerationSource auto(OverPigeon pigeon) {
    Objects.requireNonNull(pigeon, "pigeon");
    if (RobotBase.isSimulation()) {
      OnboardIMU onboard = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
      return fromOnboardImu(onboard);
    }
    return fromPigeon(pigeon);
  }

  /** Disabled source returning {@code (NaN, NaN)} (degrades estimator gracefully). */
  static AccelerationSource unavailable() {
    return () -> new Translation2d(Double.NaN, Double.NaN);
  }
}
