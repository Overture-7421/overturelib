// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.ChassisIntentBuffer.ControlIntent;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;
import java.util.function.BooleanSupplier;

/**
 * Package-private stateful wrapper around {@link YawRateDampingMath} owned by {@link
 * ChassisAuxLifecycle} to execute built-in 100 Hz teleop gyro yaw-rate damping.
 */
final class YawRateDamper {
  private static final double kExternalOmegaOverrideRadPerSec = 0.02;

  private final YawRateDampingMath.Config config;
  private final BooleanSupplier teleopSupplier;
  private double filteredOmegaRadPerSec = 0.0;
  private volatile boolean active = false;
  private volatile double lastOmegaRadPerSec = 0.0;

  /** Creates a built-in yaw-rate damper using {@code config} and {@code teleopSupplier}. */
  YawRateDamper(YawRateDampingMath.Config config, BooleanSupplier teleopSupplier) {
    this.config = Objects.requireNonNull(config, "config");
    this.teleopSupplier = Objects.requireNonNull(teleopSupplier, "teleopSupplier");
  }

  /** Returns whether built-in yaw-rate damping is enabled in configuration. */
  boolean isEnabled() {
    return config.isEnabled();
  }

  /** Returns whether built-in yaw-rate damping was armed on the most recent step. */
  boolean isActive() {
    return active;
  }

  /** Returns the most recent corrective angular velocity commanded by damping, in rad/s. */
  double getLastOmegaRadPerSec() {
    return lastOmegaRadPerSec;
  }

  /** Resets filter state and telemetry flags (called on robot disable). */
  void reset() {
    filteredOmegaRadPerSec = 0.0;
    active = false;
    lastOmegaRadPerSec = 0.0;
  }

  /**
   * Applies low-pass gyro yaw-rate damping in teleop when no rotation, X-mode, or high-rate
   * path/pose controller is active, returning {@code desired} or a damped copy.
   */
  ChassisSpeeds apply(
      ChassisSpeeds desired,
      boolean enabled,
      ControlIntent intent,
      double gyroOmegaRadPerSec,
      double fallbackWheelOmegaRadPerSec,
      double dtSeconds) {
    if (!config.isEnabled()) {
      reset();
      return desired;
    }
    boolean armed =
        enabled
            && teleopSupplier.getAsBoolean()
            && !intent.xMode()
            && intent.highRateController() == null
            && Math.abs(desired.omegaRadiansPerSecond) <= kExternalOmegaOverrideRadPerSec;
    double measuredOmega =
        Double.isFinite(gyroOmegaRadPerSec) ? gyroOmegaRadPerSec : fallbackWheelOmegaRadPerSec;
    YawRateDampingMath.Result result =
        YawRateDampingMath.step(filteredOmegaRadPerSec, armed, measuredOmega, dtSeconds, config);
    active = result.active();
    filteredOmegaRadPerSec = result.filteredOmegaRadPerSec();
    lastOmegaRadPerSec = result.dampingOmegaRadPerSec();
    if (result.dampingOmegaRadPerSec() != 0.0) {
      return new ChassisSpeeds(
          desired.vxMetersPerSecond, desired.vyMetersPerSecond, result.dampingOmegaRadPerSec());
    }
    return desired;
  }

  /** Publishes built-in yaw-rate damping status and output rate to {@link Logging}. */
  void logTelemetry() {
    if (!config.isEnabled()) {
      return;
    }
    Logging.logBoolean("/Swerve/YawRateDamping/Active", active, Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/YawRateDamping/OmegaRadPerSec",
        lastOmegaRadPerSec,
        "rad/s",
        Logging.Destination.LOG_ONLY);
  }
}
