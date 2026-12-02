// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Output of one {@link SwerveSetpointGenerator} step: feasible chassis speeds, per-module targets,
 * physics-derived longitudinal wheel forces and accelerations, and predicted drivetrain current.
 */
public final class SwerveSetpoint {
  public final ChassisVelocities chassisSpeeds;
  public final SwerveModuleVelocity[] moduleStates;
  public final double[] wheelFeedforwardNewtons;
  public final double[] wheelFeedforwardAccelMps2;
  public final double[] wheelNormalLoadsN;
  public final double estimatedDrivetrainSupplyCurrentA;
  public final double[] azimuthVelocitiesRadPerSec;

  public SwerveSetpoint(
      ChassisVelocities chassisSpeeds,
      SwerveModuleVelocity[] moduleStates,
      double[] wheelFeedforwardNewtons,
      double[] wheelFeedforwardAccelMps2,
      double[] wheelNormalLoadsN,
      double estimatedDrivetrainSupplyCurrentA) {
    this(
        chassisSpeeds,
        moduleStates,
        wheelFeedforwardNewtons,
        wheelFeedforwardAccelMps2,
        wheelNormalLoadsN,
        estimatedDrivetrainSupplyCurrentA,
        new double[moduleStates.length]);
  }

  public SwerveSetpoint(
      ChassisVelocities chassisSpeeds,
      SwerveModuleVelocity[] moduleStates,
      double[] wheelFeedforwardNewtons,
      double[] wheelFeedforwardAccelMps2,
      double[] wheelNormalLoadsN,
      double estimatedDrivetrainSupplyCurrentA,
      double[] azimuthVelocitiesRadPerSec) {
    this.chassisSpeeds = chassisSpeeds;
    this.moduleStates = moduleStates;
    this.wheelFeedforwardNewtons = wheelFeedforwardNewtons;
    this.wheelFeedforwardAccelMps2 = wheelFeedforwardAccelMps2;
    this.wheelNormalLoadsN = wheelNormalLoadsN;
    this.estimatedDrivetrainSupplyCurrentA = estimatedDrivetrainSupplyCurrentA;
    this.azimuthVelocitiesRadPerSec = azimuthVelocitiesRadPerSec;
  }

  /** Creates a stationary setpoint with modules pointed along the given angles. */
  public static SwerveSetpoint stationary(Rotation2d[] angles, double massKg) {
    int n = angles.length;
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[n];
    double[] zeros = new double[n];
    double[] loads = new double[n];
    double share = (massKg * ChassisProfile.kGravityMps2) / Math.max(1, n);
    for (int i = 0; i < n; i++) {
      states[i] = new SwerveModuleVelocity(0.0, angles[i]);
      loads[i] = share;
    }
    return new SwerveSetpoint(new ChassisVelocities(), states, zeros, zeros.clone(), loads, 0.0);
  }
}
