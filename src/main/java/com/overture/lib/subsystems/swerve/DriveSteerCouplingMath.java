// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/**
 * Pure coaxial swerve drive-to-steer bevel coupling equations.
 *
 * <p>In coaxial swerve modules (such as SDS MK4i/MK4n or WCP SwerveX), rotating the steer azimuth
 * mechanically turns the drive rotor by {@code couplingGearRatio} rotor rotations per full azimuth
 * rotation. Subtracting that coupled term from the measured drive wheel rotations and velocity
 * removes phantom wheel travel during rapid steering.
 */
final class DriveSteerCouplingMath {
  /** Utility class; not instantiable. */
  private DriveSteerCouplingMath() {}

  /**
   * Removes azimuth-coupled rotor travel from a measured wheel rotation count.
   *
   * @param measuredWheelRotations drive wheel position reported by the TalonFX after {@code
   *     SensorToMechanismRatio}, in wheel rotations
   * @param azimuthRotations module steer azimuth angle, in rotations
   * @param couplingGearRatio drive rotor rotations induced per 1 azimuth rotation ({@code 0} =
   *     uncoupled)
   * @param driveGearRatio drive rotor rotations per 1 wheel rotation (must be positive)
   * @return uncoupled wheel position, in wheel rotations
   */
  static double uncoupledWheelRotations(
      double measuredWheelRotations,
      double azimuthRotations,
      double couplingGearRatio,
      double driveGearRatio) {
    if (couplingGearRatio == 0.0 || driveGearRatio <= 0.0) {
      return measuredWheelRotations;
    }
    return measuredWheelRotations - azimuthRotations * (couplingGearRatio / driveGearRatio);
  }

  /**
   * Removes azimuth-coupled rotor speed from a measured wheel angular velocity.
   *
   * @param measuredWheelRps drive wheel velocity reported by the TalonFX after {@code
   *     SensorToMechanismRatio}, in wheel rotations per second
   * @param azimuthRps module steer azimuth angular velocity, in rotations per second
   * @param couplingGearRatio drive rotor rotations induced per 1 azimuth rotation ({@code 0} =
   *     uncoupled)
   * @param driveGearRatio drive rotor rotations per 1 wheel rotation (must be positive)
   * @return uncoupled wheel angular velocity, in wheel rotations per second
   */
  static double uncoupledWheelRps(
      double measuredWheelRps, double azimuthRps, double couplingGearRatio, double driveGearRatio) {
    if (couplingGearRatio == 0.0 || driveGearRatio <= 0.0) {
      return measuredWheelRps;
    }
    return measuredWheelRps - azimuthRps * (couplingGearRatio / driveGearRatio);
  }
}
