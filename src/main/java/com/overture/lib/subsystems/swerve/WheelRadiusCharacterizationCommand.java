// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * One-button in-place wheel-radius characterization command inspired by Team 6328.
 *
 * <p>Smoothly ramps an in-place spin so all four modules orient tangentially, waits {@value
 * #kSettleSeconds} s before capturing initial gyro heading and wheel distances so steer alignment
 * transients are excluded, and continuously publishes the measured wheel radius (meters) and
 * diameter (inches) under {@code /Swerve/Characterization/}. Hold for 1 to 3 full rotations on
 * competition carpet to catch tread wear before eliminations.
 */
public final class WheelRadiusCharacterizationCommand extends Command {
  /** Default steady spin speed, in rad/s. */
  public static final double kDefaultMaxOmegaRadPerSec = 1.0;

  /** Default spin ramp acceleration, in rad/s^2. */
  public static final double kDefaultRampRateRadPerSec2 = 0.5;

  /** Orientation settle delay before capturing start positions, in seconds. */
  static final double kSettleSeconds = 0.5;

  private static final double kMinReliableGyroRadians = Math.PI;

  private final SwerveChassis chassis;
  private final double maxOmegaRadPerSec;
  private final double rampRateRadPerSec2;
  private final DoubleSupplier clockSeconds;
  private final double avgDriveRadiusMeters;
  private final double configuredWheelRadiusMeters;

  private double startTimeSec = 0.0;
  private boolean baselineCaptured = false;
  private final double[] startWheelDistancesM = new double[4];
  private final double[] currentWheelDistancesM = new double[4];
  private Rotation2d lastGyroYaw = Rotation2d.kZero;
  private double accumulatedGyroRad = 0.0;
  private double estimatedRadiusMeters = Double.NaN;

  /**
   * Creates a wheel-radius characterization command with default spin speed ({@code 1.0 rad/s}) and
   * ramp rate ({@code 0.5 rad/s^2}). Prefer {@link SwerveChassis#wheelRadiusCharacterization()} in
   * robot code.
   *
   * @param chassis target swerve chassis
   */
  public WheelRadiusCharacterizationCommand(SwerveChassis chassis) {
    this(chassis, kDefaultMaxOmegaRadPerSec, kDefaultRampRateRadPerSec2, Timer::getFPGATimestamp);
  }

  /**
   * Creates a wheel-radius characterization command with a custom steady spin speed. Prefer {@link
   * SwerveChassis#wheelRadiusCharacterization(double)} in robot code.
   *
   * @param chassis target swerve chassis
   * @param maxOmegaRadPerSec target steady angular velocity (positive = CCW, negative = CW), in
   *     rad/s
   */
  public WheelRadiusCharacterizationCommand(SwerveChassis chassis, double maxOmegaRadPerSec) {
    this(chassis, maxOmegaRadPerSec, kDefaultRampRateRadPerSec2, Timer::getFPGATimestamp);
  }

  /** Package-private constructor injecting a deterministic clock for unit tests. */
  WheelRadiusCharacterizationCommand(
      SwerveChassis chassis,
      double maxOmegaRadPerSec,
      double rampRateRadPerSec2,
      DoubleSupplier clockSeconds) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    if (!Double.isFinite(maxOmegaRadPerSec) || Math.abs(maxOmegaRadPerSec) < 0.1) {
      throw new IllegalArgumentException("maxOmegaRadPerSec must be finite and |omega| >= 0.1");
    }
    this.maxOmegaRadPerSec = maxOmegaRadPerSec;
    this.rampRateRadPerSec2 = Math.max(0.1, rampRateRadPerSec2);
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    this.avgDriveRadiusMeters =
        WheelRadiusMath.averageDriveRadiusMeters(chassis.getProfile().moduleLocations());
    this.configuredWheelRadiusMeters = chassis.getProfile().wheelRadiusMeters();
    addRequirements(chassis);
  }

  @Override
  public void initialize() {
    startTimeSec = clockSeconds.getAsDouble();
    baselineCaptured = false;
    accumulatedGyroRad = 0.0;
    estimatedRadiusMeters = Double.NaN;
    lastGyroYaw = chassis.getRotation2d();
  }

  @Override
  public void execute() {
    double elapsed = Math.max(0.0, clockSeconds.getAsDouble() - startTimeSec);
    double omega =
        WheelRadiusMath.rampOmegaRadPerSec(elapsed, rampRateRadPerSec2, maxOmegaRadPerSec);
    chassis.setTargetSpeeds(new ChassisSpeeds(0.0, 0.0, omega));

    if (elapsed < kSettleSeconds) {
      lastGyroYaw = chassis.getRotation2d();
      return;
    }

    SwerveModulePosition[] positions = chassis.getModulePositions();
    if (!baselineCaptured) {
      captureBaseline(positions);
      return;
    }

    updateEstimate(positions);
    logTelemetry();
  }

  @Override
  public void end(boolean interrupted) {
    chassis.setTargetSpeeds(new ChassisSpeeds());
    logTelemetry();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns the latest estimated physical wheel radius in meters, or {@link Double#NaN} until
   * motion begins after settle.
   *
   * @return estimated wheel radius, in meters
   */
  public double getEstimatedWheelRadiusMeters() {
    return estimatedRadiusMeters;
  }

  /**
   * Returns the latest estimated physical wheel diameter in meters, or {@link Double#NaN} until
   * motion begins after settle.
   *
   * @return estimated wheel diameter, in meters
   */
  public double getEstimatedWheelDiameterMeters() {
    return Double.isFinite(estimatedRadiusMeters) ? 2.0 * estimatedRadiusMeters : Double.NaN;
  }

  /**
   * Returns {@code true} once the robot has rotated at least half a revolution (180 deg) and
   * produced a finite wheel-radius estimate.
   *
   * @return {@code true} when {@link #getEstimatedWheelRadiusMeters()} is reliable
   */
  public boolean hasReliableEstimate() {
    return Double.isFinite(estimatedRadiusMeters)
        && Math.abs(accumulatedGyroRad) >= kMinReliableGyroRadians;
  }

  /** Captures post-settle wheel distances and initial gyro angle. */
  private void captureBaseline(SwerveModulePosition[] positions) {
    for (int i = 0; i < 4; i++) {
      startWheelDistancesM[i] = positions[i].distanceMeters;
    }
    lastGyroYaw = chassis.getRotation2d();
    accumulatedGyroRad = 0.0;
    baselineCaptured = true;
  }

  /** Integrates unwrapped gyro rotation and updates {@link #estimatedRadiusMeters}. */
  private void updateEstimate(SwerveModulePosition[] positions) {
    Rotation2d currentYaw = chassis.getRotation2d();
    accumulatedGyroRad += MathUtil.angleModulus(currentYaw.minus(lastGyroYaw).getRadians());
    lastGyroYaw = currentYaw;
    for (int i = 0; i < 4; i++) {
      currentWheelDistancesM[i] = positions[i].distanceMeters;
    }
    double avgWheelRad =
        WheelRadiusMath.meanWheelDeltaRadians(
            startWheelDistancesM, currentWheelDistancesM, configuredWheelRadiusMeters);
    estimatedRadiusMeters =
        WheelRadiusMath.estimateWheelRadiusMeters(
            accumulatedGyroRad, avgWheelRad, avgDriveRadiusMeters);
  }

  /**
   * Publishes estimated wheel radius, diameter in inches, and spin angle through {@link Logging}.
   */
  private void logTelemetry() {
    Logging.logDouble(
        "/Swerve/Characterization/AccumulatedGyroDeg",
        Units.radiansToDegrees(accumulatedGyroRad),
        "deg",
        Logging.Destination.BOTH);
    if (Double.isFinite(estimatedRadiusMeters)) {
      Logging.logDouble(
          "/Swerve/Characterization/WheelRadiusMeters",
          estimatedRadiusMeters,
          "m",
          Logging.Destination.BOTH);
      Logging.logDouble(
          "/Swerve/Characterization/WheelDiameterInches",
          Units.metersToInches(2.0 * estimatedRadiusMeters),
          "in",
          Logging.Destination.BOTH);
    }
  }
}
