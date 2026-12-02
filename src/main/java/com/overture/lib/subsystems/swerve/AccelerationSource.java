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

  /**
   * Reads gravity-compensated planar acceleration from WPILib 2027's built-in {@link OnboardIMU}.
   *
   * <p>Returns {@code (NaN, NaN)} when the simulated onboard IMU is unmapped (reading exact {@code
   * (0, 0, 0)} proper acceleration instead of {@code ~1 g}), so callers fall back cleanly to
   * wheel/gyro kinematics instead of mistaking {@code 0} for zero physical acceleration.
   */
  static AccelerationSource fromOnboardImu(OnboardIMU imu) {
    Objects.requireNonNull(imu, "imu");
    boolean[] live = {false};
    return () -> {
      double ax = imu.getAccelX();
      double ay = imu.getAccelY();
      double az = imu.getAccelZ();
      if (!live[0]) {
        if (Math.abs(ax) > 1e-6
            || Math.abs(ay) > 1e-6
            || Math.abs(imu.getGyroRateZ()) > 1e-6
            || Math.abs(imu.getYawRadians()) > 1e-6) {
          live[0] = true;
        } else {
          return new Translation2d(Double.NaN, Double.NaN);
        }
      }
      double normSq = ax * ax + ay * ay + az * az;
      if (!Double.isFinite(normSq) || normSq < 1.0) {
        return new Translation2d(Double.NaN, Double.NaN);
      }
      // Subtract 3D gravity in body coordinates from roll (angleX) and pitch (angleY):
      // R^T * [0, 0, g] = [-g * sin(pitch), g * cos(pitch) * sin(roll), g * cos(pitch) * cos(roll)]
      // (HALSIM populates Euler angles rather than the quaternion).
      double roll = imu.getAngleX();
      double pitch = imu.getAngleY();
      double g = OverPigeon.kStandardGravityMetersPerSecondSquared;
      double gravityBodyX = -g * Math.sin(pitch);
      double gravityBodyY = g * Math.cos(pitch) * Math.sin(roll);
      return new Translation2d(ax - gravityBodyX, ay - gravityBodyY);
    };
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
