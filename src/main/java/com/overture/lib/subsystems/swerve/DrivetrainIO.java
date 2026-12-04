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

  /** Returns whether the drive motors use direct grip-clamped torque-current control. */
  boolean isUsingTorqueCurrentControl();

  /** Optimizes and cosine-scales a raw setpoint velocity against module {@code index}'s azimuth. */
  SwerveModuleVelocity conditionTargetState(int index, SwerveModuleVelocity raw);

  /** Commands module {@code index} with direct grip-clamped torque current and azimuth steering. */
  void setDirectTorqueCurrentState(
      int index,
      SwerveModuleVelocity conditioned,
      double azimuthVelocityRadPerSec,
      double torqueCurrentA,
      double maxAbsDutyCycle,
      boolean forceAngle);

  /** Commands module {@code index} with closed-loop wheel velocity and azimuth steering. */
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

  /** Returns whether optimizing {@code raw} to {@code conditioned} flipped the wheel direction. */
  static boolean wasAngleFlipped(Rotation2d raw, Rotation2d conditioned) {
    return Math.abs(raw.minus(conditioned).getRadians()) > (Math.PI * 0.5);
  }
}
