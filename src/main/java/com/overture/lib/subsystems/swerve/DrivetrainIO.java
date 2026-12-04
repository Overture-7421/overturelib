// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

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
    final SwerveModuleState[] moduleStates = {
      new SwerveModuleState(),
      new SwerveModuleState(),
      new SwerveModuleState(),
      new SwerveModuleState()
    };
    final double[] driveStatorCurrentsA = new double[4];
    final double[] driveSupplyCurrentsA = new double[4];
    final double[] driveVoltagesV = new double[4];
    Rotation2d yaw = Rotation2d.kZero;
    double gyroOmegaRadPerSec = 0.0;
    Translation2d linearAccelRobot = new Translation2d(Double.NaN, Double.NaN);
    double batteryVoltageV = 12.0;
  }

  /** Refreshes all hardware inputs in a single batched pass and populates {@code out}. */
  void readInputs(Inputs out);

  /** Returns whether the drive motors use direct grip-clamped torque-current control. */
  boolean isUsingTorqueCurrentControl();

  /** Optimizes and cosine-scales a raw setpoint velocity against module {@code index}'s azimuth. */
  SwerveModuleState conditionTargetState(int index, SwerveModuleState raw);

  /** Commands module {@code index} with direct grip-clamped torque current and azimuth steering. */
  void setDirectTorqueCurrentState(
      int index,
      SwerveModuleState conditioned,
      double azimuthVelocityRadPerSec,
      double torqueCurrentA,
      double maxAbsDutyCycle,
      boolean forceAngle);

  /** Commands module {@code index} with closed-loop wheel velocity and azimuth steering. */
  void setVelocityState(
      int index,
      SwerveModuleState target,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double ffAmps,
      double ffVolts,
      boolean forceAngle);

  /** Drives all modules straight at open-loop voltage {@code volts} (for SysId). */
  void setVoltageDriveStraight(double volts);

  /** Returns the latest commanded target state for module {@code index}. */
  SwerveModuleState getTargetState(int index);

  /** Publishes chassis and module telemetry to the active telemetry backend. */
  void publishTelemetry(
      Pose2d latestPose,
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds currentSpeeds,
      double estimatedMu,
      double estimatedBatteryROhm,
      double currentBudgetA,
      Translation2d activeCenterOfRotation,
      boolean slipping,
      double posStdDevM,
      double headingStdDevRad,
      SwerveModuleState[] measuredStates,
      SwerveModulePosition[] measuredPositions);

  /** Updates hardware connection alerts for IMU and all four modules. */
  void updateConnectionAlerts();

  /** Returns whether optimizing {@code raw} to {@code conditioned} flipped the wheel direction. */
  static boolean wasAngleFlipped(Rotation2d raw, Rotation2d conditioned) {
    return Math.abs(raw.minus(conditioned).getRadians()) > (Math.PI * 0.5);
  }
}
