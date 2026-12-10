// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import org.wpilib.math.geometry.Rotation2d;

/**
 * Pure stateless angle-wrapping, hysteresis branch selection, reachability, and coordinate-frame
 * helpers for limited overlap and continuous 360-degree turrets.
 */
public final class TurretMath {
  private static final double kCircleDeg = 360.0;
  private static final double kHalfCircleDeg = 180.0;
  private static final double kTieEpsilonDeg = 1e-9;

  /**
   * Result of choosing a bounded or continuous turret angle for a desired robot-relative heading.
   *
   * @param setpointDegrees resolved unwrapped turret target angle in degrees
   * @param reachable {@code true} when the desired angle is physically reachable without hitting a
   *     dead zone
   * @param wrappedBranch {@code true} when resolving the target required jumping across a 360-deg
   *     wrap branch ({@code |setpointDegrees - currentTargetDeg| > 180 deg})
   */
  public record WrapResult(double setpointDegrees, boolean reachable, boolean wrappedBranch) {}

  /** Utility class; not instantiable. */
  private TurretMath() {}

  /**
   * Resolves a desired robot-relative angle (in degrees) to the optimal turret setpoint given soft
   * limits {@code [minDeg, maxDeg]} or continuous slip-ring mode.
   *
   * <p>In limited mode, enumerates every equivalent angle {@code wrapped + 360*k} inside {@code
   * [minDeg, maxDeg]}, penalizes switching wrap branches by {@code hysteresisDeg} to prevent
   * overlap-boundary chatter, breaks exact 180-deg ties toward the center of travel, and clamps to
   * the angularly closest limit (with {@code reachable = false}) if the target lies inside a
   * physical dead zone on a less-than-360-deg turret.
   *
   * @param desiredRobotRelativeDeg desired robot-relative heading, in degrees
   * @param currentTargetDeg current commanded or measured turret angle, in degrees
   * @param minDeg reverse soft limit, in degrees (ignored when {@code continuous} is {@code true})
   * @param maxDeg forward soft limit, in degrees (ignored when {@code continuous} is {@code true})
   * @param hysteresisDeg extra branch-switch penalty in degrees to suppress overlap chatter
   * @param continuous {@code true} for unlimited 360-degree slip-ring turrets
   * @return immutable {@link WrapResult} containing the resolved angle and reachability metadata
   */
  public static WrapResult chooseWrappedSetpoint(
      double desiredRobotRelativeDeg,
      double currentTargetDeg,
      double minDeg,
      double maxDeg,
      double hysteresisDeg,
      boolean continuous) {
    if (!Double.isFinite(desiredRobotRelativeDeg)) {
      double safe = continuous ? currentTargetDeg : Math.clamp(currentTargetDeg, minDeg, maxDeg);
      return new WrapResult(safe, false, false);
    }
    if (continuous) {
      double delta = DualEncoderMath.wrapDegrees180(desiredRobotRelativeDeg - currentTargetDeg);
      return new WrapResult(currentTargetDeg + delta, true, false);
    }
    double lo = Math.min(minDeg, maxDeg);
    double hi = Math.max(minDeg, maxDeg);
    return chooseLimitedSetpoint(
        desiredRobotRelativeDeg, currentTargetDeg, lo, hi, Math.max(0.0, hysteresisDeg));
  }

  /** Evaluates all 360-degree equivalents within {@code [lo, hi]} or clamps to the nearest stop. */
  private static WrapResult chooseLimitedSetpoint(
      double desiredDeg, double currentTargetDeg, double lo, double hi, double hysteresisDeg) {
    double wrapped = DualEncoderMath.wrapDegrees180(desiredDeg);
    double center = 0.5 * (lo + hi);
    int kMin = (int) Math.floor((lo - wrapped) / kCircleDeg) - 1;
    int kMax = (int) Math.ceil((hi - wrapped) / kCircleDeg) + 1;

    double bestDeg = Double.NaN;
    double bestCost = Double.POSITIVE_INFINITY;
    for (int k = kMin; k <= kMax; k++) {
      double candidate = wrapped + kCircleDeg * k;
      if (candidate < lo - kTieEpsilonDeg || candidate > hi + kTieEpsilonDeg) {
        continue;
      }
      candidate = Math.clamp(candidate, lo, hi);
      double dist = Math.abs(candidate - currentTargetDeg);
      double cost = dist + (dist > kHalfCircleDeg ? hysteresisDeg : 0.0);
      if (isBetterCandidate(candidate, cost, bestDeg, bestCost, center)) {
        bestCost = cost;
        bestDeg = candidate;
      }
    }
    if (Double.isFinite(bestDeg)) {
      return new WrapResult(bestDeg, true, Math.abs(bestDeg - currentTargetDeg) > kHalfCircleDeg);
    }
    return clampToNearestLimit(wrapped, lo, hi, center);
  }

  /** Returns {@code true} if {@code candidate} beats {@code bestDeg} by cost or center tiebreak. */
  private static boolean isBetterCandidate(
      double candidate, double cost, double bestDeg, double bestCost, double center) {
    if (cost < bestCost - kTieEpsilonDeg) {
      return true;
    }
    return Math.abs(cost - bestCost) <= kTieEpsilonDeg
        && Double.isFinite(bestDeg)
        && Math.abs(candidate - center) < Math.abs(bestDeg - center);
  }

  /** Picks whichever travel stop lies angularly closer to an unreachable dead-zone target. */
  private static WrapResult clampToNearestLimit(
      double wrappedDeg, double lo, double hi, double center) {
    double errLo = Math.abs(DualEncoderMath.wrapDegrees180(wrappedDeg - lo));
    double errHi = Math.abs(DualEncoderMath.wrapDegrees180(wrappedDeg - hi));
    if (Math.abs(errLo - errHi) <= kTieEpsilonDeg) {
      double pick = Math.abs(lo - center) <= Math.abs(hi - center) ? lo : hi;
      return new WrapResult(pick, false, false);
    }
    return new WrapResult(errLo < errHi ? lo : hi, false, false);
  }

  /**
   * Returns {@code true} when turret error exceeds {@code thresholdDeg} and should be driven by
   * smooth profiled Motion Magic rather than direct velocity-feedforward position tracking.
   *
   * @param currentDeg current measured turret angle, in degrees
   * @param targetDeg commanded target turret angle, in degrees
   * @param thresholdDeg switchover threshold, in degrees
   * @return {@code true} if Motion Magic profiling should be used
   */
  public static boolean shouldUseMotionMagic(
      double currentDeg, double targetDeg, double thresholdDeg) {
    return Math.abs(targetDeg - currentDeg) > Math.max(0.0, thresholdDeg);
  }

  /**
   * Suppresses tiny setpoint jitter smaller than {@code deadbandDeg}.
   *
   * @param nextTargetDeg newly computed target angle, in degrees
   * @param prevTargetDeg previously latched target angle, in degrees
   * @param deadbandDeg minimum change required to update the target, in degrees
   * @return {@code nextTargetDeg} if change exceeds deadband, otherwise {@code prevTargetDeg}
   */
  public static double applyDeadband(
      double nextTargetDeg, double prevTargetDeg, double deadbandDeg) {
    if (!Double.isFinite(prevTargetDeg) || !Double.isFinite(nextTargetDeg)) {
      return nextTargetDeg;
    }
    return Math.abs(nextTargetDeg - prevTargetDeg) > Math.max(0.0, deadbandDeg)
        ? nextTargetDeg
        : prevTargetDeg;
  }

  /**
   * Clamps a raw turret angle to {@code [minDeg, maxDeg]} unless {@code continuous} is {@code
   * true}.
   *
   * @param degrees target angle in degrees
   * @param minDeg reverse soft limit in degrees
   * @param maxDeg forward soft limit in degrees
   * @param continuous {@code true} for unlimited continuous rotation
   * @return bounded or unmodified angle in degrees
   */
  public static double clampDegrees(
      double degrees, double minDeg, double maxDeg, boolean continuous) {
    if (continuous) {
      return degrees;
    }
    return MechanismMath.clamp(degrees, Math.min(minDeg, maxDeg), Math.max(minDeg, maxDeg));
  }

  /**
   * Converts a desired field-relative muzzle heading into a robot-relative turret angle in degrees.
   *
   * @param desiredFieldHeading desired field-relative heading
   * @param chassisHeading current field-relative robot chassis heading
   * @return robot-relative turret angle in degrees
   */
  public static double fieldToRobotRelativeDegrees(
      Rotation2d desiredFieldHeading, Rotation2d chassisHeading) {
    return desiredFieldHeading.minus(chassisHeading).getDegrees();
  }

  /**
   * Computes the field-relative muzzle heading from the chassis heading and robot-relative turret
   * angle.
   *
   * @param chassisHeading current field-relative robot chassis heading
   * @param turretAngleDegrees current robot-relative turret angle, in degrees
   * @return field-relative turret muzzle heading
   */
  public static Rotation2d robotRelativeToFieldHeading(
      Rotation2d chassisHeading, double turretAngleDegrees) {
    return chassisHeading.plus(Rotation2d.fromDegrees(turretAngleDegrees));
  }

  /**
   * Computes optional cable-chain spring compensation feedforward volts when a limited turret wraps
   * beyond its neutral cable zone (inspired by v1 Shelby's cable-spring compensation).
   *
   * @param turretAngleDegrees current turret angle, in degrees
   * @param forwardZoneDeg positive angle beyond which forward cable tension acts, in degrees
   * @param reverseZoneDeg negative angle beyond which reverse cable tension acts, in degrees
   * @param springVolts feedforward magnitude in volts when beyond the neutral zone
   * @return arbitrary feedforward voltage in volts ({@code +springVolts}, {@code -springVolts}, or
   *     {@code 0.0})
   */
  public static double cableSpringFeedForwardVolts(
      double turretAngleDegrees, double forwardZoneDeg, double reverseZoneDeg, double springVolts) {
    if (springVolts == 0.0 || !Double.isFinite(turretAngleDegrees)) {
      return 0.0;
    }
    if (turretAngleDegrees > forwardZoneDeg) {
      return springVolts;
    }
    if (turretAngleDegrees < reverseZoneDeg) {
      return -springVolts;
    }
    return 0.0;
  }
}
