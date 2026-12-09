// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;
import java.util.function.DoubleUnaryOperator;

/**
 * Pure stateless ballistic lead-iteration, release-latency lookahead, and predicted-miss math for
 * shoot-on-the-move targeting ({@link ShotSolver} and {@link TargetingWhileMoving}).
 *
 * <p>All quantities are SI in the WPILib field frame (meters, m/s, m/s^2, seconds, radians).
 */
public final class MovingTargetMath {
  /**
   * Output of fixed-point virtual-target iteration.
   *
   * @param virtualTargetMeters compensated virtual field target location, in meters
   * @param virtualDistanceMeters distance from shooter to {@code virtualTargetMeters}, in meters
   * @param timeOfFlightSeconds converged projectile time of flight, in seconds
   * @param converged {@code true} if iteration reached the requested tolerance
   */
  public record LeadResult(
      Translation2d virtualTargetMeters,
      double virtualDistanceMeters,
      double timeOfFlightSeconds,
      boolean converged) {}

  /** Utility class; not instantiable. */
  private MovingTargetMath() {}

  /**
   * Extrapolates {@code robotPose} forward by {@code latencySeconds} using field-relative velocity
   * and optional acceleration to account for loop, indexer, and shooter release latency.
   *
   * @param robotPose current estimated robot pose
   * @param fieldSpeed field-relative chassis velocity
   * @param fieldAccel field-relative chassis acceleration (nullable)
   * @param latencySeconds non-negative lookahead latency, in seconds
   * @return predicted future robot pose at {@code t + latencySeconds}
   */
  public static Pose2d extrapolatePose(
      Pose2d robotPose, ChassisSpeeds fieldSpeed, ChassisAccels fieldAccel, double latencySeconds) {
    Objects.requireNonNull(robotPose, "robotPose");
    Objects.requireNonNull(fieldSpeed, "fieldSpeed");
    double dt = Double.isFinite(latencySeconds) && latencySeconds > 0.0 ? latencySeconds : 0.0;
    if (dt == 0.0) {
      return robotPose;
    }
    double ax =
        (fieldAccel != null && Double.isFinite(fieldAccel.axMetersPerSecondSquared))
            ? fieldAccel.axMetersPerSecondSquared
            : 0.0;
    double ay =
        (fieldAccel != null && Double.isFinite(fieldAccel.ayMetersPerSecondSquared))
            ? fieldAccel.ayMetersPerSecondSquared
            : 0.0;
    double halfDtSq = 0.5 * dt * dt;
    double predX = robotPose.getX() + fieldSpeed.vxMetersPerSecond * dt + ax * halfDtSq;
    double predY = robotPose.getY() + fieldSpeed.vyMetersPerSecond * dt + ay * halfDtSq;
    Rotation2d predHeading =
        robotPose.getRotation().plus(Rotation2d.fromRadians(fieldSpeed.omegaRadiansPerSecond * dt));
    return new Pose2d(predX, predY, predHeading);
  }

  /**
   * Solves the fixed-point moving-target equation {@code virtualTarget = realTarget - tof(dist) *
   * (v + a * accelCompFactor)} from {@code shooterLocation}.
   *
   * @param shooterLocation field-relative shooter launch point, in meters
   * @param realTarget field-relative stationary target, in meters
   * @param vxMps shooter field-relative X velocity, in m/s
   * @param vyMps shooter field-relative Y velocity, in m/s
   * @param axMps2 shooter field-relative X acceleration, in m/s^2
   * @param ayMps2 shooter field-relative Y acceleration, in m/s^2
   * @param accelCompFactor acceleration lead time constant, in seconds
   * @param distanceToFlightTimeSec function mapping distance (m) to flight time (s)
   * @param maxIterations maximum fixed-point iterations (must be >= 1)
   * @param toleranceSec flight-time convergence tolerance, in seconds
   * @return converged virtual target, distance, flight time, and convergence status
   */
  public static LeadResult solveVirtualTarget(
      Translation2d shooterLocation,
      Translation2d realTarget,
      double vxMps,
      double vyMps,
      double axMps2,
      double ayMps2,
      double accelCompFactor,
      DoubleUnaryOperator distanceToFlightTimeSec,
      int maxIterations,
      double toleranceSec) {
    Objects.requireNonNull(shooterLocation, "shooterLocation");
    Objects.requireNonNull(realTarget, "realTarget");
    Objects.requireNonNull(distanceToFlightTimeSec, "distanceToFlightTimeSec");

    double effVx = vxMps + axMps2 * accelCompFactor;
    double effVy = vyMps + ayMps2 * accelCompFactor;
    double shotTime =
        distanceToFlightTimeSec.applyAsDouble(realTarget.getDistance(shooterLocation));
    Translation2d virtualTarget = realTarget;
    double virtualDist = realTarget.getDistance(shooterLocation);
    boolean converged = false;

    int iters = Math.max(1, maxIterations);
    for (int i = 0; i < iters; i++) {
      virtualTarget =
          new Translation2d(
              realTarget.getX() - shotTime * effVx, realTarget.getY() - shotTime * effVy);
      virtualDist = virtualTarget.getDistance(shooterLocation);
      double nextShotTime = distanceToFlightTimeSec.applyAsDouble(virtualDist);
      if (Math.abs(nextShotTime - shotTime) <= toleranceSec) {
        shotTime = nextShotTime;
        converged = true;
        break;
      }
      shotTime = nextShotTime;
    }
    return new LeadResult(virtualTarget, virtualDist, shotTime, converged);
  }

  /**
   * Computes the Euclidean landing miss distance at the real target (meters) caused by a heading
   * aiming error and optional radial launch-speed error. Use this to replace arbitrary fixed
   * chassis-speed shot gates with a physical miss-radius check.
   *
   * @param virtualDistanceMeters effective ballistic range to the virtual target, in meters
   * @param headingErrorRadians wrapped angular error between actual and desired aim heading, in
   *     radians
   * @param timeOfFlightSeconds projectile time of flight, in seconds
   * @param radialSpeedErrorMps optional radial launch-speed mismatch (0.0 if flywheel is at speed),
   *     in m/s
   * @return predicted Euclidean miss distance at the target plane, in meters
   */
  public static double predictedMissMeters(
      double virtualDistanceMeters,
      double headingErrorRadians,
      double timeOfFlightSeconds,
      double radialSpeedErrorMps) {
    double dist =
        Double.isFinite(virtualDistanceMeters) ? Math.max(0.0, virtualDistanceMeters) : 0.0;
    double err =
        Double.isFinite(headingErrorRadians) ? MathUtil.angleModulus(headingErrorRadians) : 0.0;
    double tof = Double.isFinite(timeOfFlightSeconds) ? Math.max(0.0, timeOfFlightSeconds) : 0.0;
    double vErr = Double.isFinite(radialSpeedErrorMps) ? radialSpeedErrorMps : 0.0;

    // Exact 2D chord error of aiming rotated by err plus radial velocity mismatch over flight time.
    double actualRange = dist + vErr * tof;
    double dx = actualRange * Math.cos(err) - dist;
    double dy = actualRange * Math.sin(err);
    return Math.hypot(dx, dy);
  }
}
