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
  /** Feasible robot-relative chassis velocities for this tick. */
  public final ChassisVelocities chassisSpeeds;

  /** Per-module target velocities and optimized steer angles (FL, FR, BL, BR). */
  public final SwerveModuleVelocity[] moduleStates;

  /** Longitudinal tire feedforward forces along each wheel's rolling axis, in Newtons. */
  public final double[] wheelFeedforwardNewtons;

  /** Longitudinal wheel acceleration feedforward for each module, in m/s^2. */
  public final double[] wheelFeedforwardAccelMps2;

  /** Quasi-static vertical normal load supported by each corner wheel, in Newtons. */
  public final double[] wheelNormalLoadsN;

  /** Predicted total drivetrain battery supply current draw for this setpoint, in amps. */
  public final double estimatedDrivetrainSupplyCurrentA;

  /** Analytical azimuth angular velocity feedforward for each module, in rad/s. */
  public final double[] azimuthVelocitiesRadPerSec;

  /**
   * Constructs a {@code SwerveSetpoint} with zero azimuth velocity feedforward. Used when building
   * initial or stationary setpoints.
   *
   * @param chassisSpeeds feasible robot-relative chassis velocities
   * @param moduleStates per-module target velocities and angles
   * @param wheelFeedforwardNewtons longitudinal wheel feedforward forces in Newtons
   * @param wheelFeedforwardAccelMps2 longitudinal wheel accelerations in m/s^2
   * @param wheelNormalLoadsN per-wheel normal forces in Newtons
   * @param estimatedDrivetrainSupplyCurrentA predicted drivetrain supply current in amps
   */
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

  /**
   * Constructs a complete {@code SwerveSetpoint} including analytical azimuth velocity feedforward.
   * Produced on every call to {@link SwerveSetpointGenerator#generate}.
   *
   * @param chassisSpeeds feasible robot-relative chassis velocities
   * @param moduleStates per-module target velocities and angles
   * @param wheelFeedforwardNewtons longitudinal wheel feedforward forces in Newtons
   * @param wheelFeedforwardAccelMps2 longitudinal wheel accelerations in m/s^2
   * @param wheelNormalLoadsN per-wheel normal forces in Newtons
   * @param estimatedDrivetrainSupplyCurrentA predicted drivetrain supply current in amps
   * @param azimuthVelocitiesRadPerSec per-module steer velocity feedforward in rad/s
   */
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

  /**
   * Creates a stationary setpoint with zero wheel speeds, equal static corner loads, and modules
   * pointed along {@code angles}. Use to seed {@link SwerveSetpointGenerator} at startup or in unit
   * tests.
   *
   * @param angles initial steer angles of each module
   * @param massKg total robot mass in kilograms
   * @return stationary swerve setpoint
   */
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
