// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Objects;

/**
 * Immutable output of {@link ShotSolver} for a single control tick, providing everything a chassis,
 * turret, hood, and flywheel need to execute a compensated shot on the move.
 *
 * @param realTargetMeters original stationary field target coordinate, in meters
 * @param virtualTargetMeters motion-compensated virtual target coordinate, in meters
 * @param predictedShooterLocationMeters latency-compensated field location of the shooter, in
 *     meters
 * @param aimHeading desired field-relative robot heading (already including {@code
 *     robotFaceOffset})
 * @param aimOmegaRadPerSec first-order field bearing angular velocity feedforward, in rad/s
 * @param aimAlphaRadPerSec2 second-order field bearing angular acceleration feedforward, in rad/s^2
 * @param turretAimRateRadPerSec robot-relative turret angular velocity feedforward, in rad/s
 * @param virtualDistanceMeters effective range from shooter to virtual target (use this to look up
 *     flywheel RPM and hood angle), in meters
 * @param realDistanceMeters static range from shooter to real target, in meters
 * @param timeOfFlightSeconds converged projectile time of flight, in seconds
 * @param valid {@code true} when target range is finite and outside singularity range
 */
public record ShotSolution(
    Translation2d realTargetMeters,
    Translation2d virtualTargetMeters,
    Translation2d predictedShooterLocationMeters,
    Rotation2d aimHeading,
    double aimOmegaRadPerSec,
    double aimAlphaRadPerSec2,
    double turretAimRateRadPerSec,
    double virtualDistanceMeters,
    double realDistanceMeters,
    double timeOfFlightSeconds,
    boolean valid) {

  /**
   * Returns the signed wrapped heading error ({@code aimHeading - currentRobotHeading}) in {@code
   * [-pi, pi]} radians. Use this to log aim convergence or feed custom readiness checks.
   *
   * @param currentRobotHeading current estimated field-relative robot heading
   * @return wrapped heading error, in radians
   */
  public double headingErrorRadians(Rotation2d currentRobotHeading) {
    Objects.requireNonNull(currentRobotHeading, "currentRobotHeading");
    return MathUtil.angleModulus(aimHeading.minus(currentRobotHeading).getRadians());
  }

  /**
   * Predicts the Euclidean landing miss distance at the real target (in meters) if the projectile
   * were launched right now at {@code currentRobotHeading} with nominal launch speed. Use this to
   * gate shooting on true physical target opening radius instead of an arbitrary speed threshold.
   *
   * @param currentRobotHeading current estimated field-relative robot heading
   * @return predicted Euclidean miss distance at the target, in meters
   */
  public double predictedMissMeters(Rotation2d currentRobotHeading) {
    return predictedMissMeters(currentRobotHeading, 0.0);
  }

  /**
   * Predicts the Euclidean landing miss distance at the real target (in meters) given both heading
   * aiming error and radial launch-speed mismatch.
   *
   * @param currentRobotHeading current estimated field-relative robot heading
   * @param radialSpeedErrorMps radial projectile launch-speed mismatch, in m/s
   * @return predicted Euclidean miss distance at the target, in meters
   */
  public double predictedMissMeters(Rotation2d currentRobotHeading, double radialSpeedErrorMps) {
    if (!valid) {
      return Double.POSITIVE_INFINITY;
    }
    return MovingTargetMath.predictedMissMeters(
        virtualDistanceMeters,
        headingErrorRadians(currentRobotHeading),
        timeOfFlightSeconds,
        radialSpeedErrorMps);
  }

  /**
   * Returns {@code true} when this solution is valid and {@link #predictedMissMeters(Rotation2d)}
   * is at most {@code maxMissMeters}. Use this directly in launch-readiness predicates.
   *
   * @param currentRobotHeading current estimated field-relative robot heading
   * @param maxMissMeters maximum acceptable landing miss radius, in meters
   * @return {@code true} when the predicted shot lands within {@code maxMissMeters} of the target
   */
  public boolean isWithinMissRadius(Rotation2d currentRobotHeading, double maxMissMeters) {
    return valid && predictedMissMeters(currentRobotHeading) <= Math.max(0.0, maxMissMeters);
  }
}
