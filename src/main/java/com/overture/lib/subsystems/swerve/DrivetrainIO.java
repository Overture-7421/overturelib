// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Package-private drivetrain I/O seam between {@link SwerveChassis} and physical or simulated
 * swerve hardware. Satisfied by {@link PhoenixDrivetrainIO} on robots and an in-memory adapter in
 * JUnit orchestration tests.
 */
interface DrivetrainIO {
  /** Reusable per-loop sensor snapshot populated by value inside {@link #readInputs(Inputs)}. */
  final class Inputs {
    final SwerveModulePosition[] modulePositions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    final SwerveModuleVelocity[] moduleStates = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };
    final double[] driveStatorCurrentsA = new double[4];
    final double[] driveSupplyCurrentsA = new double[4];
    final double[] driveVoltagesV = new double[4];
    final double[] turnVoltagesV = new double[4];
    final double[] turnVelocitiesRadPerSec = new double[4];
    final double[] driveClosedLoopFeedForward = new double[4];
    final boolean[] usesTorqueCurrentControl = new boolean[4];
    final double[] driveTempsC = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    final double[] turnTempsC = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    final List<OdometrySample> odometrySamples = new ArrayList<>(16);
    Rotation2d yaw = Rotation2d.ZERO;
    double gyroOmegaRadPerSec = 0.0;
    double pitchDegrees = 0.0;
    double rollDegrees = 0.0;
    Translation2d linearAccelRobot = new Translation2d(Double.NaN, Double.NaN);
    double batteryVoltageV = 12.0;
  }

  /**
   * Refreshes and populates all four module states, IMU readings, and battery voltage into {@code
   * out}.
   */
  void readInputs(Inputs out);

  /** Dispatches the four resolved per-module commands to hardware (or X-mode lock when flagged). */
  void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake);

  /** Locks all four wheels straight forward and applies open-loop {@code volts} for SysId. */
  void setVoltageDriveStraight(double volts);

  /** Applies open-loop steer {@code volts} across all four modules for steer SysId. */
  default void setVoltageTurn(double volts) {}

  /** Updates Driver Station disconnection alerts for the Pigeon 2 and all four swerve modules. */
  void updateConnectionAlerts();

  /** Asynchronously applies Coast ({@code true}) or Brake ({@code false}) neutral mode. */
  default void setNeutralCoast(boolean coast) {}

  /** Asynchronously updates each drive motor's hardware supply-current limit, in amps. */
  default void setDriveSupplyCurrentLimit(double perMotorAmps) {}

  /**
   * Drains any buffered high-rate {@link OdometrySample}s into {@code out} without performing a
   * full 50 Hz CAN sensor refresh. Used by the 100 Hz inner control loop.
   *
   * @param out destination list cleared or appended by caller
   * @return number of high-rate samples drained
   */
  default int drainHighRateSamples(List<OdometrySample> out) {
    return 0;
  }

  /** Stops any background sampling resources owned by this I/O implementation. */
  default void close() {}
}
