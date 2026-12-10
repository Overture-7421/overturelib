// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Pure stateless unit conversions, range clamping, homing contact checks, and stall helpers shared
 * across all default OvertureLib mechanisms.
 */
public final class MechanismMath {
  private static final double kTwoPi = 2.0 * Math.PI;
  private static final double kDegreesPerRotation = 360.0;
  private static final double kSecondsPerMinute = 60.0;

  /** Utility class; not instantiable. */
  private MechanismMath() {}

  /**
   * Computes motor rotor rotations per linear meter of travel for a drum- or sprocket-driven
   * elevator or climber.
   *
   * <p>Use {@code stageMultiplier = 1.0} for continuous rigging (carriage moves 1x cable travel)
   * and {@code stageMultiplier = 2.0} for a 2-stage cascade elevator where the carriage moves twice
   * the first-stage drum travel.
   *
   * @param gearRatio motor rotor rotations per drum rotation (must be positive)
   * @param drumRadiusMeters effective drum or pitch radius, in meters (must be positive)
   * @param stageMultiplier carriage travel per unit drum cable travel (must be positive; 1.0 for
   *     continuous rigging)
   * @return motor rotor rotations per meter of carriage travel
   * @throws IllegalArgumentException if any argument is non-finite or non-positive
   */
  public static double rotorRotationsPerMeter(
      double gearRatio, double drumRadiusMeters, double stageMultiplier) {
    if (!Double.isFinite(gearRatio) || gearRatio <= 0.0) {
      throw new IllegalArgumentException("gearRatio must be positive: " + gearRatio);
    }
    if (!Double.isFinite(drumRadiusMeters) || drumRadiusMeters <= 0.0) {
      throw new IllegalArgumentException("drumRadiusMeters must be positive: " + drumRadiusMeters);
    }
    if (!Double.isFinite(stageMultiplier) || stageMultiplier <= 0.0) {
      throw new IllegalArgumentException("stageMultiplier must be positive: " + stageMultiplier);
    }
    return gearRatio / (kTwoPi * drumRadiusMeters * stageMultiplier);
  }

  /**
   * Maps {@code value} linearly into {@code [0.0, 1.0]} between {@code startValue} (returning
   * {@code 0.0}) and {@code endValue} (returning {@code 1.0}). Supports reversed endpoints (for
   * example, {@code startValue = 80 deg} stowed to {@code endValue = 4 deg} deployed).
   *
   * @param value current measured value
   * @param startValue endpoint corresponding to fraction {@code 0.0}
   * @param endValue endpoint corresponding to fraction {@code 1.0}
   * @return normalized fraction clamped to {@code [0.0, 1.0]}
   */
  public static double normalizedFraction(double value, double startValue, double endValue) {
    double span = endValue - startValue;
    if (!Double.isFinite(value) || !Double.isFinite(span) || Math.abs(span) < 1e-9) {
      return 0.0;
    }
    return Math.clamp((value - startValue) / span, 0.0, 1.0);
  }

  /**
   * Clamps {@code value} into {@code [min, max]}, returning {@code min} for non-finite inputs.
   *
   * @param value input value
   * @param min inclusive lower bound
   * @param max inclusive upper bound
   * @return clamped value in {@code [min, max]}
   */
  public static double clamp(double value, double min, double max) {
    if (!Double.isFinite(value)) {
      return min;
    }
    return Math.clamp(value, min, max);
  }

  /**
   * Converts degrees to full mechanism rotations.
   *
   * @param degrees angle in degrees
   * @return angle in rotations
   */
  public static double degreesToRotations(double degrees) {
    return degrees / kDegreesPerRotation;
  }

  /**
   * Converts full mechanism rotations to degrees.
   *
   * @param rotations angle in rotations
   * @return angle in degrees
   */
  public static double rotationsToDegrees(double rotations) {
    return rotations * kDegreesPerRotation;
  }

  /**
   * Converts angular velocity from radians per second to rotations per second.
   *
   * @param radiansPerSecond angular velocity in rad/s
   * @return angular velocity in rotations per second
   */
  public static double radiansPerSecToRps(double radiansPerSecond) {
    return radiansPerSecond / kTwoPi;
  }

  /**
   * Converts angular velocity from rotations per second to degrees per second.
   *
   * @param rotationsPerSecond angular velocity in rotations per second
   * @return angular velocity in degrees per second
   */
  public static double rpsToDegreesPerSec(double rotationsPerSecond) {
    return rotationsPerSecond * kDegreesPerRotation;
  }

  /**
   * Converts rotations per second to revolutions per minute.
   *
   * @param rotationsPerSecond angular velocity in rotations per second
   * @return angular velocity in RPM
   */
  public static double rpsToRpm(double rotationsPerSecond) {
    return rotationsPerSecond * kSecondsPerMinute;
  }

  /**
   * Converts revolutions per minute to rotations per second.
   *
   * @param rpm angular velocity in RPM
   * @return angular velocity in rotations per second
   */
  public static double rpmToRps(double rpm) {
    return rpm / kSecondsPerMinute;
  }

  /**
   * Converts flywheel angular speed (rotations per second) to wheel surface speed (m/s).
   *
   * @param rotationsPerSecond wheel speed in rotations per second
   * @param wheelRadiusMeters wheel radius in meters
   * @return surface speed in m/s (0.0 if {@code wheelRadiusMeters <= 0})
   */
  public static double rpsToSurfaceSpeedMps(double rotationsPerSecond, double wheelRadiusMeters) {
    if (!Double.isFinite(rotationsPerSecond)
        || !Double.isFinite(wheelRadiusMeters)
        || wheelRadiusMeters <= 0.0) {
      return 0.0;
    }
    return rotationsPerSecond * kTwoPi * wheelRadiusMeters;
  }

  /**
   * Converts desired wheel surface speed (m/s) to flywheel angular speed (rotations per second).
   *
   * @param surfaceSpeedMps target wheel surface speed in m/s
   * @param wheelRadiusMeters wheel radius in meters (must be positive)
   * @return flywheel speed in rotations per second
   * @throws IllegalArgumentException if {@code wheelRadiusMeters} is not positive
   */
  public static double surfaceSpeedMpsToRps(double surfaceSpeedMps, double wheelRadiusMeters) {
    if (!Double.isFinite(wheelRadiusMeters) || wheelRadiusMeters <= 0.0) {
      throw new IllegalArgumentException(
          "wheelRadiusMeters must be positive: " + wheelRadiusMeters);
    }
    return surfaceSpeedMps / (kTwoPi * wheelRadiusMeters);
  }

  /**
   * Returns {@code true} when {@code actual} is finite and within {@code tolerance} of {@code
   * target}.
   *
   * @param actual measured value
   * @param target setpoint value
   * @param tolerance non-negative absolute tolerance
   * @return {@code true} if {@code |actual - target| <= tolerance}
   */
  public static boolean isWithinTolerance(double actual, double target, double tolerance) {
    return Double.isFinite(actual)
        && Double.isFinite(target)
        && Math.abs(actual - target) <= Math.max(0.0, tolerance);
  }

  /**
   * Evaluates instantaneous hard-stop homing contact using speed and optional stator current.
   *
   * @param velocityUnitsPerSec measured mechanism velocity in mechanism units per second
   * @param statorCurrentAmps measured peak motor stator current in amps
   * @param velocityThresholdUnitsPerSec maximum speed considered stopped at the hard stop
   * @param minStatorCurrentAmps minimum stator current required (0.0 disables current gating)
   * @return {@code true} when the mechanism satisfies instantaneous hard-stop contact conditions
   */
  public static boolean isHomingContactDetected(
      double velocityUnitsPerSec,
      double statorCurrentAmps,
      double velocityThresholdUnitsPerSec,
      double minStatorCurrentAmps) {
    boolean slowEnough =
        Double.isFinite(velocityUnitsPerSec)
            && Math.abs(velocityUnitsPerSec) <= Math.max(0.0, velocityThresholdUnitsPerSec);
    boolean currentEnough =
        minStatorCurrentAmps <= 0.0
            || (Double.isFinite(statorCurrentAmps) && statorCurrentAmps >= minStatorCurrentAmps);
    return slowEnough && currentEnough;
  }

  /**
   * Evaluates instantaneous roller stall or game-piece capture from stator current and speed.
   *
   * @param velocityRps measured roller velocity in rotations per second
   * @param statorCurrentAmps measured peak motor stator current in amps
   * @param maxVelocityRps maximum speed considered stalled ({@code POSITIVE_INFINITY} for
   *     current-only detection)
   * @param minStatorCurrentAmps minimum stator current indicating stall/contact, in amps
   * @return {@code true} when instantaneous stall criteria are met
   */
  public static boolean isRollerStalled(
      double velocityRps,
      double statorCurrentAmps,
      double maxVelocityRps,
      double minStatorCurrentAmps) {
    boolean currentHigh =
        Double.isFinite(statorCurrentAmps)
            && statorCurrentAmps >= Math.max(0.0, minStatorCurrentAmps);
    boolean slowEnough =
        !Double.isFinite(maxVelocityRps)
            || (Double.isFinite(velocityRps)
                && Math.abs(velocityRps) <= Math.max(0.0, maxVelocityRps));
    return currentHigh && slowEnough;
  }

  /**
   * Returns {@code true} when a single-axis mechanism speed is within {@code stopThreshold}.
   *
   * @param velocityUnitsPerSec measured velocity in mechanism units per second
   * @param stopThreshold non-negative speed threshold
   * @return {@code true} when at rest
   */
  public static boolean isMechanismStopped(double velocityUnitsPerSec, double stopThreshold) {
    return Double.isFinite(velocityUnitsPerSec)
        && Math.abs(velocityUnitsPerSec) <= Math.max(0.0, stopThreshold);
  }

  /**
   * Computes a bounded positive loop period from consecutive timestamps with spike fallback.
   *
   * @param nowSeconds current monotonic timestamp in seconds
   * @param lastSeconds previous monotonic timestamp in seconds (or {@code NaN} on first call)
   * @param fallbackDtSeconds nominal loop period used on first call or timestamp spikes
   * @return positive bounded loop period in seconds
   */
  public static double safeDtSeconds(
      double nowSeconds, double lastSeconds, double fallbackDtSeconds) {
    if (!Double.isFinite(nowSeconds) || !Double.isFinite(lastSeconds)) {
      return fallbackDtSeconds;
    }
    double dt = nowSeconds - lastSeconds;
    return (dt > 0.0 && dt < 0.5) ? dt : fallbackDtSeconds;
  }

  /**
   * Accumulates continuous dwell time while {@code condition} holds and resets to {@code 0.0} when
   * false.
   *
   * @param currentDwellSeconds prior accumulated dwell time in seconds
   * @param condition whether the debounced condition currently holds
   * @param dtSeconds elapsed loop period in seconds
   * @return updated dwell time in seconds
   */
  public static double updateDwellSeconds(
      double currentDwellSeconds, boolean condition, double dtSeconds) {
    if (!condition) {
      return 0.0;
    }
    double safeDt = Double.isFinite(dtSeconds) && dtSeconds > 0.0 ? dtSeconds : 0.0;
    return Math.max(0.0, currentDwellSeconds) + safeDt;
  }
}
