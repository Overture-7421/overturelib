// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Package-private actuation commands crossing the {@link DrivetrainIO} seam, decoupled from {@link
 * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics}.
 */
sealed interface DrivetrainCommand
    permits DrivetrainCommand.ClosedLoop,
        DrivetrainCommand.DriveSysId,
        DrivetrainCommand.TurnSysId {

  /** Converts dynamics {@link ModuleCommand}s into swerve {@link WheelTarget}s in place. */
  static void copyWheelTargets(
      ModuleCommand[] cmds, WheelTarget[] outTargets, SwerveModuleState[] outStates) {
    for (int i = 0; i < 4; i++) {
      ModuleCommand mc = cmds[i];
      outStates[i] = mc.targetState();
      outTargets[i] =
          new WheelTarget(
              mc.targetState(),
              mc.azimuthVelocityRadPerSec(),
              mc.wheelAccelMps2(),
              mc.feedforwardStatorAmps(),
              mc.feedforwardVolts());
    }
  }

  /** Returns a defensive copy of the four measured swerve module positions. */
  static SwerveModulePosition[] copyModulePositions(SwerveModulePosition[] src) {
    SwerveModulePosition[] copy = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      copy[i] = new SwerveModulePosition(src[i].distanceMeters, src[i].angle);
    }
    return copy;
  }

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
      SwerveModuleState targetState,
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
