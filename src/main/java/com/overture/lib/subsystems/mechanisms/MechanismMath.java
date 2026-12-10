// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import edu.wpi.first.math.MathUtil;

/**
 * Pure, stateless math helpers shared across all default OvertureLib mechanisms.
 *
 * <p>"Stateless" means these methods do not remember anything from earlier ticks -- they take
 * numbers in and return the exact calculated result out, which makes them easy to read and test.
 * They cover unit conversions (rotations, degrees, RPM, surface speed), clamping values inside safe
 * bounds, checking whether a mechanism has reached its target or hit a hard stop, and measuring
 * debounce (sustained wait) timers.
 */
public final class MechanismMath {
  private static final double kTwoPi = 2.0 * Math.PI;
  private static final double kDegreesPerRotation = 360.0;
  private static final double kSecondsPerMinute = 60.0;

  /** Utility class with only static helper methods; cannot be instantiated. */
  private MechanismMath() {}

  /**
   * Computes how many full turns the motor shaft (the <em>rotor</em>) must spin to move a drum- or
   * sprocket-driven elevator or climber by 1 meter.
   *
   * <p>Passing this value to a TalonFX's {@code SensorToMechanismRatio} lets the motor controller
   * report position directly in meters and speed in meters per second instead of raw motor turns.
   *
   * <p>The {@code stageMultiplier} accounts for how the string or chain is rigged: use {@code 1.0}
   * for <em>continuous rigging</em> (the carriage moves the exact same distance as the rope pulled
   * onto the drum) and {@code 2.0} for a 2-stage <em>cascade elevator</em> (each stage pulls the
   * next stage at the same time, so the top carriage moves twice as far as the drum cable).
   *
   * @param gearRatio motor rotor turns per 1 full drum/sprocket turn (for example, {@code 10.0} for
   *     a 10:1 reduction gearbox; must be positive)
   * @param drumRadiusMeters effective radius from the center of the drum/sprocket to the center of
   *     the rope or chain, in meters (must be positive)
   * @param stageMultiplier carriage travel per unit of drum cable travel ({@code 1.0} for
   *     continuous rigging, {@code 2.0} for 2-stage cascade; must be positive)
   * @return motor rotor rotations per meter of carriage travel
   * @throws IllegalArgumentException if any argument is not finite or not positive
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
   * Converts a measurement into a <em>normalized fraction</em> from {@code 0.0} (0%) to {@code 1.0}
   * (100%) between {@code startValue} and {@code endValue}.
   *
   * <p>Values past either endpoint are clamped to {@code 0.0} or {@code 1.0}. Reversed endpoints
   * work too -- for example, an intake that is stowed at {@code 80 deg} and deployed down at {@code
   * 4 deg} maps {@code 80 -> 0.0}, {@code 42 -> 0.5}, and {@code 4 -> 1.0}. Useful for telling the
   * drivetrain how extended an elevator or intake is so anti-tip protection can adjust.
   *
   * @param value current measured position or sensor value
   * @param startValue position that should report {@code 0.0} (0%)
   * @param endValue position that should report {@code 1.0} (100%)
   * @return normalized progress clamped into {@code [0.0, 1.0]}
   */
  public static double normalizedFraction(double value, double startValue, double endValue) {
    double span = endValue - startValue;
    if (!Double.isFinite(value) || !Double.isFinite(span) || Math.abs(span) < 1e-9) {
      return 0.0;
    }
    return MathUtil.clamp((value - startValue) / span, 0.0, 1.0);
  }

  /**
   * Forces (<em>clamps</em>) {@code value} to stay inside the safe range {@code [min, max]}. If
   * {@code value} is invalid ({@code NaN} or infinite), returns {@code min} instead so bad math can
   * never send a wild command to a motor.
   *
   * @param value input number to limit
   * @param min lowest allowed value (inclusive)
   * @param max highest allowed value (inclusive)
   * @return {@code value} capped between {@code min} and {@code max}
   */
  public static double clamp(double value, double min, double max) {
    if (!Double.isFinite(value)) {
      return min;
    }
    return MathUtil.clamp(value, min, max);
  }

  /**
   * Converts an angle in degrees into full mechanism rotations (360 degrees = 1.0 rotation).
   * Phoenix 6 motor controllers measure angles in rotations, while students usually think in
   * degrees.
   *
   * @param degrees angle in degrees
   * @return equivalent angle in full rotations
   */
  public static double degreesToRotations(double degrees) {
    return degrees / kDegreesPerRotation;
  }

  /**
   * Converts full mechanism rotations into degrees (1.0 rotation = 360 degrees).
   *
   * @param rotations angle in full rotations
   * @return equivalent angle in degrees
   */
  public static double rotationsToDegrees(double rotations) {
    return rotations * kDegreesPerRotation;
  }

  /**
   * Converts angular velocity from radians per second (used by WPILib math and {@code ShotSolver})
   * into rotations per second (used by Phoenix 6 motor controllers). One full turn is {@code 2*pi}
   * radians.
   *
   * @param radiansPerSecond spin speed in radians per second
   * @return spin speed in rotations per second (RPS)
   */
  public static double radiansPerSecToRps(double radiansPerSecond) {
    return radiansPerSecond / kTwoPi;
  }

  /**
   * Converts angular velocity from rotations per second into degrees per second (1 RPS = 360
   * deg/s).
   *
   * @param rotationsPerSecond spin speed in rotations per second
   * @return spin speed in degrees per second
   */
  public static double rpsToDegreesPerSec(double rotationsPerSecond) {
    return rotationsPerSecond * kDegreesPerRotation;
  }

  /**
   * Converts rotations per second (RPS) into revolutions per minute (RPM) by multiplying by 60.
   *
   * @param rotationsPerSecond spin speed in rotations per second
   * @return spin speed in revolutions per minute (RPM)
   */
  public static double rpsToRpm(double rotationsPerSecond) {
    return rotationsPerSecond * kSecondsPerMinute;
  }

  /**
   * Converts revolutions per minute (RPM) into rotations per second (RPS) by dividing by 60.
   *
   * @param rpm spin speed in revolutions per minute
   * @return spin speed in rotations per second (RPS)
   */
  public static double rpmToRps(double rpm) {
    return rpm / kSecondsPerMinute;
  }

  /**
   * Converts a flywheel's spin speed (rotations per second) into its outer-edge <em>surface
   * speed</em> (tangential speed in meters per second) using the wheel circumference {@code 2 * pi
   * * radius}. Surface speed is helpful for estimating how fast a game piece leaves the shooter.
   *
   * @param rotationsPerSecond wheel spin speed in rotations per second
   * @param wheelRadiusMeters radius from wheel axle to outer rubber edge, in meters
   * @return outer-rim surface speed in m/s (returns {@code 0.0} if {@code wheelRadiusMeters <= 0})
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
   * Converts a desired wheel rim <em>surface speed</em> (m/s) into the flywheel spin speed
   * (rotations per second) needed to achieve it.
   *
   * @param surfaceSpeedMps desired outer-rim speed in meters per second
   * @param wheelRadiusMeters radius from wheel axle to outer rubber edge, in meters (must be
   *     positive)
   * @return required flywheel speed in rotations per second (RPS)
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
   * Checks whether a measured value is close enough to its target (within {@code tolerance}) to
   * count as "at target." Real mechanisms never sit at the exact decimal setpoint because of
   * friction and sensor noise, so a small tolerance band tells commands when it is safe to move on
   * or fire.
   *
   * @param actual current measured value (for example, height in meters or speed in RPS)
   * @param target desired setpoint in the same units
   * @param tolerance maximum allowed error {@code |actual - target|} (non-negative)
   * @return {@code true} if both numbers are valid and {@code |actual - target| <= tolerance}
   */
  public static boolean isWithinTolerance(double actual, double target, double tolerance) {
    return Double.isFinite(actual)
        && Double.isFinite(target)
        && Math.abs(actual - target) <= Math.max(0.0, tolerance);
  }

  /**
   * Checks on a single tick whether a mechanism looks like it has touched its physical hard stop
   * during <em>hard-stop homing</em> (driving slowly into the end of travel to find zero).
   *
   * <p>Contact is detected when the mechanism's speed drops below {@code
   * velocityThresholdUnitsPerSec} AND (if {@code minStatorCurrentAmps > 0}) the motor's <em>stator
   * current</em> (the torque-producing current inside the motor windings, which spikes when pushed
   * against a solid stop) is at least {@code minStatorCurrentAmps}. Callers pair this with a
   * debounce timer ({@link #updateDwellSeconds}) so a brief mechanical bump does not falsely zero
   * the encoder.
   *
   * @param velocityUnitsPerSec measured speed in mechanism units per second (m/s or deg/s)
   * @param statorCurrentAmps measured peak motor stator current in amps
   * @param velocityThresholdUnitsPerSec maximum speed still considered "stopped against the hard
   *     stop"
   * @param minStatorCurrentAmps minimum stator current required to confirm contact ({@code 0.0}
   *     checks speed only)
   * @return {@code true} if the hard-stop contact condition holds on this tick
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
   * Checks on a single tick whether a roller motor is <em>stalled</em> (slowed down or stopped
   * while pulling high torque current), which commonly means an intake has grabbed a game piece or
   * jammed.
   *
   * <p>When a roller grips a game piece, the motor has to push harder so its <em>stator
   * current</em> (current inside the motor windings) rises while its spin speed drops. Pass {@link
   * Double#POSITIVE_INFINITY} for {@code maxVelocityRps} to detect purely from high stator current.
   *
   * @param velocityRps measured roller spin speed in rotations per second
   * @param statorCurrentAmps measured peak motor stator current in amps
   * @param maxVelocityRps maximum speed considered stalled ({@code POSITIVE_INFINITY} ignores
   *     speed)
   * @param minStatorCurrentAmps minimum stator current that indicates contact or stall, in amps
   * @return {@code true} when instantaneous stall/capture conditions hold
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
   * Checks whether a mechanism is effectively standing still (speed at or below {@code
   * stopThreshold}), used before switching a disabled motor to Coast mode.
   *
   * @param velocityUnitsPerSec measured mechanism speed in mechanism units per second
   * @param stopThreshold maximum speed still counted as stopped
   * @return {@code true} when the mechanism is at rest
   */
  public static boolean isMechanismStopped(double velocityUnitsPerSec, double stopThreshold) {
    return Double.isFinite(velocityUnitsPerSec)
        && Math.abs(velocityUnitsPerSec) <= Math.max(0.0, stopThreshold);
  }

  /**
   * Computes the elapsed time ({@code dt}, in seconds) since the previous robot loop tick, falling
   * back to {@code fallbackDtSeconds} (typically 0.02 s = 20 ms) on the very first tick or if a
   * clock jump/pause makes the gap unrealistic ({@code <= 0} or {@code >= 0.5 s}).
   *
   * @param nowSeconds current robot clock timestamp in seconds
   * @param lastSeconds previous tick's timestamp in seconds (or {@code NaN} on the first call)
   * @param fallbackDtSeconds safe default loop period in seconds
   * @return clean positive loop period {@code dt} in seconds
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
   * Updates a <em>debounce</em> (continuous <em>dwell</em>) timer: adds {@code dtSeconds} while
   * {@code condition} stays {@code true}, and immediately resets to {@code 0.0} if {@code
   * condition} becomes {@code false}.
   *
   * <p>Debouncing prevents noisy 1-tick spikes (like a brief current spike on motor startup or a
   * bump on the field) from triggering homing, stall detection, or disabled coasting until the
   * condition has stayed true for a full continuous duration.
   *
   * @param currentDwellSeconds time accumulated so far while {@code condition} has stayed true, in
   *     seconds
   * @param condition whether the condition is currently true on this tick
   * @param dtSeconds time elapsed since the last tick, in seconds
   * @return updated continuous dwell time in seconds ({@code 0.0} when {@code condition} is false)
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
