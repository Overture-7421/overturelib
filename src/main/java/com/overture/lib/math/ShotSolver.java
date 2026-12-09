// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;

/**
 * Year-agnostic shoot-on-the-move solver inspired by 6328 and 1678 shooting pipelines.
 *
 * <p>Combines release-latency pose lookahead, off-center shooter/turret kinematics ({@code v +
 * omega x r}), tight fixed-point time-of-flight lead iteration, first- and second-order bearing
 * rate/acceleration feedforwards, and physical miss-radius readiness into a single {@link
 * ShotSolution} per loop.
 */
public final class ShotSolver {
  private static final double kDefaultAccelCompFactorSec = 0.01;
  private static final double kDefaultMinRangeMeters = 0.50;
  private static final int kDefaultMaxIterations = 12;
  private static final double kDefaultToleranceSec = 1e-4;

  private final InterpolatingTable distanceToFlightTimeSec;
  private final Translation2d robotToShooterMeters;
  private final Rotation2d robotFaceOffset;
  private final double latencySeconds;
  private final double accelCompFactorSec;
  private final double minRangeMeters;

  /**
   * Constructs a {@code ShotSolver} for a center-mounted forward-facing shooter with zero release
   * latency. Use this for quick setup; use the full constructor when your shooter is offset or
   * rear-facing.
   *
   * @param distanceToFlightTimeSec lookup table mapping shot distance (meters) to flight time
   *     (seconds)
   */
  public ShotSolver(InterpolatingTable distanceToFlightTimeSec) {
    this(
        distanceToFlightTimeSec,
        Translation2d.kZero,
        Rotation2d.kZero,
        0.0,
        kDefaultAccelCompFactorSec,
        kDefaultMinRangeMeters);
  }

  /**
   * Constructs a {@code ShotSolver} with shooter offset, facing offset, and release latency
   * lookahead. Use this in robot code for rear-mounted shooters (pass {@code Rotation2d.kPi}) or
   * off-center turrets with measured feeder/release delay.
   *
   * @param distanceToFlightTimeSec lookup table mapping shot distance (meters) to flight time
   *     (seconds)
   * @param robotToShooterMeters shooter launch offset in robot frame (+X forward, +Y left), in
   *     meters
   * @param robotFaceOffset heading offset of the shooting robot face ({@code Rotation2d.kZero} =
   *     front, {@code Rotation2d.kPi} = back)
   * @param latencySeconds release/command lookahead latency, in seconds
   */
  public ShotSolver(
      InterpolatingTable distanceToFlightTimeSec,
      Translation2d robotToShooterMeters,
      Rotation2d robotFaceOffset,
      double latencySeconds) {
    this(
        distanceToFlightTimeSec,
        robotToShooterMeters,
        robotFaceOffset,
        latencySeconds,
        kDefaultAccelCompFactorSec,
        kDefaultMinRangeMeters);
  }

  /**
   * Constructs a fully customized {@code ShotSolver}. Use this when tuning acceleration lead or the
   * minimum singularity-guard range floor.
   *
   * @param distanceToFlightTimeSec lookup table mapping shot distance (meters) to flight time
   *     (seconds)
   * @param robotToShooterMeters shooter launch offset in robot frame (+X forward, +Y left), in
   *     meters
   * @param robotFaceOffset heading offset of the shooting robot face
   * @param latencySeconds release/command lookahead latency, in seconds
   * @param accelCompFactorSec acceleration extrapolation lead factor, in seconds
   * @param minRangeMeters minimum range floor for bearing-rate denominators, in meters
   */
  public ShotSolver(
      InterpolatingTable distanceToFlightTimeSec,
      Translation2d robotToShooterMeters,
      Rotation2d robotFaceOffset,
      double latencySeconds,
      double accelCompFactorSec,
      double minRangeMeters) {
    this.distanceToFlightTimeSec =
        Objects.requireNonNull(distanceToFlightTimeSec, "distanceToFlightTimeSec");
    this.robotToShooterMeters =
        Objects.requireNonNull(robotToShooterMeters, "robotToShooterMeters");
    this.robotFaceOffset = Objects.requireNonNull(robotFaceOffset, "robotFaceOffset");
    this.latencySeconds =
        Double.isFinite(latencySeconds) && latencySeconds >= 0.0 ? latencySeconds : 0.0;
    this.accelCompFactorSec = Double.isFinite(accelCompFactorSec) ? accelCompFactorSec : 0.0;
    this.minRangeMeters =
        Double.isFinite(minRangeMeters) && minRangeMeters >= 0.0
            ? minRangeMeters
            : kDefaultMinRangeMeters;
  }

  /**
   * Solves a compensated shot from field-relative robot velocity and acceleration. Use this when
   * your caller already holds field-relative kinematics.
   *
   * @param robotPose current estimated robot pose
   * @param fieldRelativeSpeed current field-relative chassis velocities
   * @param fieldRelativeAccel current field-relative chassis accelerations (nullable)
   * @param realTargetMeters stationary field-relative target coordinate, in meters
   * @return immutable {@link ShotSolution} for this control tick
   */
  public ShotSolution solve(
      Pose2d robotPose,
      ChassisSpeeds fieldRelativeSpeed,
      ChassisAccels fieldRelativeAccel,
      Translation2d realTargetMeters) {
    Objects.requireNonNull(robotPose, "robotPose");
    Objects.requireNonNull(fieldRelativeSpeed, "fieldRelativeSpeed");
    Objects.requireNonNull(realTargetMeters, "realTargetMeters");

    Pose2d predictedPose =
        MovingTargetMath.extrapolatePose(
            robotPose, fieldRelativeSpeed, fieldRelativeAccel, latencySeconds);
    Translation2d shooterPos = AimRateMath.shooterLocation(predictedPose, robotToShooterMeters);
    ChassisSpeeds shooterVel =
        AimRateMath.shooterVelocity(predictedPose, fieldRelativeSpeed, robotToShooterMeters);
    double ax = fieldRelativeAccel != null ? fieldRelativeAccel.axMetersPerSecondSquared : 0.0;
    double ay = fieldRelativeAccel != null ? fieldRelativeAccel.ayMetersPerSecondSquared : 0.0;
    double realDist = realTargetMeters.getDistance(shooterPos);

    MovingTargetMath.LeadResult lead =
        MovingTargetMath.solveVirtualTarget(
            shooterPos,
            realTargetMeters,
            shooterVel.vxMetersPerSecond,
            shooterVel.vyMetersPerSecond,
            ax,
            ay,
            accelCompFactorSec,
            distanceToFlightTimeSec::get,
            kDefaultMaxIterations,
            kDefaultToleranceSec);

    return buildSolution(
        predictedPose,
        shooterPos,
        shooterVel,
        fieldRelativeAccel,
        realTargetMeters,
        realDist,
        lead);
  }

  /**
   * Solves a compensated shot directly from robot-relative chassis velocities and accelerations (as
   * returned by {@code SwerveChassis.getCurrentSpeeds()} and {@code getCurrentAccels()}). Use this
   * inside aiming commands so caller code stays one line with no manual frame conversions.
   *
   * @param robotPose current estimated robot pose
   * @param robotRelativeSpeed current robot-relative chassis velocities
   * @param robotRelativeAccel current robot-relative chassis accelerations (nullable)
   * @param realTargetMeters stationary field-relative target coordinate, in meters
   * @return immutable {@link ShotSolution} for this control tick
   */
  public ShotSolution solveFromRobotRelative(
      Pose2d robotPose,
      ChassisSpeeds robotRelativeSpeed,
      ChassisAccels robotRelativeAccel,
      Translation2d realTargetMeters) {
    Objects.requireNonNull(robotPose, "robotPose");
    Objects.requireNonNull(robotRelativeSpeed, "robotRelativeSpeed");
    ChassisSpeeds fieldSpeed =
        ChassisSpeeds.fromRobotRelativeSpeeds(robotRelativeSpeed, robotPose.getRotation());
    ChassisAccels fieldAccel =
        robotRelativeAccel != null
            ? ChassisAccels.fromRobotRelativeAccels(robotRelativeAccel, robotPose.getRotation())
            : new ChassisAccels();
    return solve(robotPose, fieldSpeed, fieldAccel, realTargetMeters);
  }

  /**
   * Returns the configured shooter offset in the robot frame (+X forward, +Y left), in meters.
   *
   * @return shooter offset in robot meters
   */
  public Translation2d getRobotToShooterMeters() {
    return robotToShooterMeters;
  }

  /**
   * Returns the configured robot face offset applied to aim headings.
   *
   * @return robot face offset rotation
   */
  public Rotation2d getRobotFaceOffset() {
    return robotFaceOffset;
  }

  /**
   * Returns the configured release-latency lookahead duration, in seconds.
   *
   * @return lookahead latency, in seconds
   */
  public double getLatencySeconds() {
    return latencySeconds;
  }

  /** Assembles {@link ShotSolution} bearings, rate/accel feedforwards, and validity flags. */
  private ShotSolution buildSolution(
      Pose2d predictedPose,
      Translation2d shooterPos,
      ChassisSpeeds shooterVel,
      ChassisAccels fieldAccel,
      Translation2d realTarget,
      double realDist,
      MovingTargetMath.LeadResult lead) {
    Translation2d virtualTarget = lead.virtualTargetMeters();
    boolean valid =
        Double.isFinite(lead.virtualDistanceMeters()) && lead.virtualDistanceMeters() > 1e-3;
    Rotation2d aimHeading =
        AimRateMath.fieldAimHeading(
            shooterPos, virtualTarget, robotFaceOffset, predictedPose.getRotation());
    double aimOmega =
        AimRateMath.fieldAimRate(shooterPos, shooterVel, virtualTarget, minRangeMeters);
    double aimAlpha =
        AimRateMath.fieldAimAccel(
            shooterPos, shooterVel, fieldAccel, virtualTarget, minRangeMeters);
    double turretRate =
        AimRateMath.turretAimRate(shooterPos, shooterVel, virtualTarget, minRangeMeters);
    return new ShotSolution(
        realTarget,
        virtualTarget,
        shooterPos,
        aimHeading,
        aimOmega,
        aimAlpha,
        turretRate,
        lead.virtualDistanceMeters(),
        realDist,
        lead.timeOfFlightSeconds(),
        valid);
  }
}
