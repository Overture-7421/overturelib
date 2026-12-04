// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Package-private drivetrain I/O seam between {@link SwerveChassis} and physical or simulated
 * swerve hardware. Satisfied by {@link PhoenixDrivetrainIO} on robots and an in-memory adapter in
 * JUnit orchestration tests.
 */
interface DrivetrainIO {
  /** Reusable per-loop sensor snapshot populated by {@link #readInputs(Inputs)}. */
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
    Rotation2d yaw = Rotation2d.ZERO;
    double gyroOmegaRadPerSec = 0.0;
    Translation2d linearAccelRobot = new Translation2d(Double.NaN, Double.NaN);
    double batteryVoltageV = 12.0;
  }

  /** Refreshes all hardware inputs in a single batched pass and populates {@code out}. */
  void readInputs(Inputs out);

  /**
   * Commands module {@code index} with 1000 Hz onboard TalonFX velocity control and grip- /
   * battery-clamped feedforward.
   */
  void setVelocityState(
      int index,
      SwerveModuleVelocity target,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double ffAmps,
      double ffVolts,
      boolean forceAngle);

  /** Drives all modules straight at open-loop voltage {@code volts} (for SysId). */
  void setVoltageDriveStraight(double volts);

  /** Returns the latest commanded target state for module {@code index}. */
  SwerveModuleVelocity getTargetState(int index);

  /** Publishes chassis and module telemetry to the active telemetry backend. */
  void publishTelemetry(
      Pose2d latestPose,
      ChassisVelocities desiredSpeeds,
      ChassisVelocities currentSpeeds,
      double estimatedMu,
      double estimatedBatteryROhm,
      double currentBudgetA,
      Translation2d activeCenterOfRotation,
      boolean slipping,
      double posStdDevM,
      double headingStdDevRad,
      SwerveModuleVelocity[] measuredStates,
      SwerveModulePosition[] measuredPositions);

  /** Updates hardware connection alerts for IMU and all four modules. */
  void updateConnectionAlerts();
}
