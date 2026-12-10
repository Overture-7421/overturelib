// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Pure math for aiming turrets smoothly around physical limits, preventing wrap chatter with
 * <em>hysteresis</em>, detecting unreachable <em>dead zones</em>, and converting between
 * field-relative and robot-relative headings.
 *
 * <p>Most FRC turrets carry motor wires and cannot spin infinitely, so they travel over an
 * <em>overlap range</em> such as {@code -205 deg} to {@code +205 deg}. Because {@code +190 deg} and
 * {@code -170 deg} point in the exact same direction, this class decides which angle to command
 * without tangling wires or oscillating back and forth near the boundary.
 */
public final class TurretMath {
  private static final double kCircleDeg = 360.0;
  private static final double kHalfCircleDeg = 180.0;
  private static final double kTieEpsilonDeg = 1e-9;

  /**
   * Result of choosing the safest turret angle for a desired pointing direction.
   *
   * @param setpointDegrees exact unwrapped angle (in degrees) to command the turret motor to
   * @param reachable {@code true} if the turret can physically point in the desired direction;
   *     {@code false} if the direction falls inside an unreachable <em>dead zone</em> on a turret
   *     with less than 360 degrees of travel
   * @param wrappedBranch {@code true} if reaching the target forced the turret to spin the long way
   *     around onto a different 360-degree <em>wrap branch</em> ({@code |setpointDegrees -
   *     currentTargetDeg| > 180 deg}) to avoid hitting a physical stop
   */
  public record WrapResult(double setpointDegrees, boolean reachable, boolean wrappedBranch) {}

  /** Utility class with only static helper methods; cannot be instantiated. */
  private TurretMath() {}

  /**
   * Picks the best turret angle (in degrees) to point at {@code desiredRobotRelativeDeg} while
   * respecting soft limits {@code [minDeg, maxDeg]} or continuous 360-degree slip-ring mode.
   *
   * <p>In limited mode, the method checks every equivalent pointing angle ({@code wrapped + 360*k})
   * that fits inside {@code [minDeg, maxDeg]}:
   *
   * <ul>
   *   <li><strong>Hysteresis:</strong> switching to a different 360-degree branch pays an extra
   *       {@code hysteresisDeg} cost penalty. Hysteresis means adding a small reluctance to switch
   *       sides near an overlap boundary, so tiny noise when pointing near {@code +/-180 deg} never
   *       causes the turret to violently flip back and forth.
   *   <li><strong>Center tie-break:</strong> if two branches are the exact same distance away (a
   *       180-degree flip), prefers the side closer to the center of travel so cables unwind rather
   *       than winding tighter.
   *   <li><strong>Dead-zone clamping:</strong> on a turret with less than 360 degrees of travel
   *       (like {@code [-120, +120] deg}), if the target lies behind the turret where it cannot
   *       physically reach, clamps to whichever limit points closer and reports {@code reachable =
   *       false}.
   * </ul>
   *
   * @param desiredRobotRelativeDeg desired pointing angle relative to the front of the robot, in
   *     degrees
   * @param currentTargetDeg turret's current commanded or measured angle, in degrees
   * @param minDeg reverse (most negative) soft limit in degrees (ignored when {@code continuous} is
   *     {@code true})
   * @param maxDeg forward (most positive) soft limit in degrees (ignored when {@code continuous} is
   *     {@code true})
   * @param hysteresisDeg extra angle penalty (in degrees) against switching wrap branches near the
   *     overlap boundary
   * @param continuous {@code true} for an unlimited 360-degree slip-ring turret that always takes
   *     the shortest path without limits
   * @return immutable {@link WrapResult} containing the chosen angle, reachability, and wrap flag
   */
  public static WrapResult chooseWrappedSetpoint(
      double desiredRobotRelativeDeg,
      double currentTargetDeg,
      double minDeg,
      double maxDeg,
      double hysteresisDeg,
      boolean continuous) {
    if (!Double.isFinite(desiredRobotRelativeDeg)) {
      double safe =
          continuous ? currentTargetDeg : MathUtil.clamp(currentTargetDeg, minDeg, maxDeg);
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

  /**
   * Evaluates every 360-degree equivalent inside {@code [lo, hi]} using distance plus hysteresis
   * penalty, or falls back to the nearest stop if the target is inside a dead zone.
   */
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
      candidate = MathUtil.clamp(candidate, lo, hi);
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

  /**
   * Compares a candidate turret angle against the current best by lower total cost, breaking exact
   * ties in favor of the angle closer to the center of travel.
   */
  private static boolean isBetterCandidate(
      double candidate, double cost, double bestDeg, double bestCost, double center) {
    if (cost < bestCost - kTieEpsilonDeg) {
      return true;
    }
    return Math.abs(cost - bestCost) <= kTieEpsilonDeg
        && Double.isFinite(bestDeg)
        && Math.abs(candidate - center) < Math.abs(bestDeg - center);
  }

  /**
   * When a target sits in a physical dead zone (unreachable on a {@code < 360 deg} turret), picks
   * whichever end-stop points closer to the desired direction and marks {@code reachable = false}.
   */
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
   * Decides whether the turret is far enough from its target ({@code |error| > thresholdDeg}) to
   * use smooth <em>Motion Magic</em> speed profiling instead of direct velocity-feedforward
   * tracking.
   *
   * <p>Motion Magic prevents giant overshoot when spinning 300+ degrees to wrap around, while
   * direct position+velocity tracking locks tightly onto moving targets once the barrel is close.
   *
   * @param currentDeg current measured turret angle, in degrees
   * @param targetDeg desired target turret angle, in degrees
   * @param thresholdDeg angular error threshold (in degrees) where Motion Magic takes over
   * @return {@code true} if the turret should use Motion Magic profiling
   */
  public static boolean shouldUseMotionMagic(
      double currentDeg, double targetDeg, double thresholdDeg) {
    return Math.abs(targetDeg - currentDeg) > Math.max(0.0, thresholdDeg);
  }

  /**
   * Applies a small <em>deadband</em> (ignore-zone) to target updates: if {@code nextTargetDeg}
   * moved by less than {@code deadbandDeg} from {@code prevTargetDeg}, keeps {@code prevTargetDeg}.
   * This stops tiny camera or odometry jitter from making the turret motor constantly twitch.
   *
   * @param nextTargetDeg newly computed target angle, in degrees
   * @param prevTargetDeg previously held target angle, in degrees
   * @param deadbandDeg smallest target change worth updating, in degrees
   * @return {@code nextTargetDeg} if the change exceeds {@code deadbandDeg}, else {@code
   *     prevTargetDeg}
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
   * Limits a turret angle to stay inside {@code [minDeg, maxDeg]} for bounded turrets, or leaves it
   * untouched when {@code continuous} is {@code true} (slip-ring turrets with no stops).
   *
   * @param degrees target angle in degrees
   * @param minDeg reverse soft limit in degrees
   * @param maxDeg forward soft limit in degrees
   * @param continuous {@code true} for unlimited continuous rotation
   * @return clamped angle for limited turrets, or unmodified {@code degrees} when continuous
   */
  public static double clampDegrees(
      double degrees, double minDeg, double maxDeg, boolean continuous) {
    if (continuous) {
      return degrees;
    }
    return MechanismMath.clamp(degrees, Math.min(minDeg, maxDeg), Math.max(minDeg, maxDeg));
  }

  /**
   * Converts a desired <em>field-relative</em> aim direction (compass direction on the field, such
   * as "aim toward the Hub") into a <em>robot-relative</em> turret angle (angle relative to the
   * front of the chassis) by subtracting the robot's current heading.
   *
   * @param desiredFieldHeading desired aiming direction on the field
   * @param chassisHeading current direction the robot chassis is facing on the field
   * @return angle the turret needs to point relative to the robot's front, in degrees
   */
  public static double fieldToRobotRelativeDegrees(
      Rotation2d desiredFieldHeading, Rotation2d chassisHeading) {
    return desiredFieldHeading.minus(chassisHeading).getDegrees();
  }

  /**
   * Converts the turret's current robot-relative angle back into a <em>field-relative</em> muzzle
   * heading (where the shooter barrel is physically pointing on the field right now) by adding the
   * chassis heading and turret angle together.
   *
   * @param chassisHeading current direction the robot chassis is facing on the field
   * @param turretAngleDegrees current turret angle relative to the front of the robot, in degrees
   * @return direction the turret barrel is pointing on the field
   */
  public static Rotation2d robotRelativeToFieldHeading(
      Rotation2d chassisHeading, double turretAngleDegrees) {
    return chassisHeading.plus(Rotation2d.fromDegrees(turretAngleDegrees));
  }

  /**
   * Computes optional <em>cable-spring feedforward</em> volts to counteract stiff drag-chain or
   * energy-chain cables that push back against a turret when twisted far from center (inspired by
   * v1 Shelby).
   *
   * <p>Inside the relaxed center zone {@code [reverseZoneDeg, forwardZoneDeg]}, returns {@code 0.0
   * V}. Beyond either edge, adds {@code +springVolts} or {@code -springVolts} ahead of time so the
   * PID controller does not lag behind cable stiffness.
   *
   * @param turretAngleDegrees current turret angle, in degrees
   * @param forwardZoneDeg positive angle beyond which cable tension resists further positive turn
   * @param reverseZoneDeg negative angle beyond which cable tension resists further negative turn
   * @param springVolts voltage push magnitude (in volts) applied beyond the relaxed zone
   * @return extra feedforward voltage ({@code +springVolts}, {@code -springVolts}, or {@code 0.0})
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
