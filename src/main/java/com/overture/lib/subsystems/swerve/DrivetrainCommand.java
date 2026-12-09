// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Package-private actuation commands crossing the {@link DrivetrainIO} seam, decoupled from {@link
 * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics}.
 */
sealed interface DrivetrainCommand
    permits DrivetrainCommand.ClosedLoop,
        DrivetrainCommand.DriveSysId,
        DrivetrainCommand.TurnSysId {

  /**
   * Resolved single-corner closed-loop velocity and feedforward target crossing the hardware seam.
   *
   * @param targetState target wheel speed (m/s) and azimuth angle
   * @param azimuthVelocityRadPerSec desired azimuth angular velocity feedforward, in rad/s
   * @param wheelAccelMps2 commanded linear wheel acceleration feedforward, in m/s^2
   * @param feedforwardStatorAmps torque-current stator feedforward, in amps
   * @param feedforwardVolts closed-loop voltage feedforward, in volts
   */
  record WheelTarget(
      SwerveModuleVelocity targetState,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double feedforwardStatorAmps,
      double feedforwardVolts) {}

  /**
   * Closed-loop four-corner swerve velocity command (or defensive X-mode wheel lock when {@code
   * lockX} is {@code true}).
   *
   * @param modules four per-corner wheel targets (FL, FR, BL, BR)
   * @param lockX {@code true} to force wheel azimuths and brake override for X-mode lock
   */
  record ClosedLoop(WheelTarget[] modules, boolean lockX) implements DrivetrainCommand {}

  /**
   * Open-loop drive characterization voltage command with all four wheels locked straight forward.
   *
   * @param volts drive motor voltage, in volts
   */
  record DriveSysId(double volts) implements DrivetrainCommand {}

  /**
   * Open-loop steer characterization voltage command across all four modules.
   *
   * @param volts turn motor voltage, in volts
   */
  record TurnSysId(double volts) implements DrivetrainCommand {}
}
