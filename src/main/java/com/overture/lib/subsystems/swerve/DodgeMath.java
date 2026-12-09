// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Package-private pure trajectory, lateral cut, and raised-cosine yaw sweep math helpers for {@link
 * SwerveDodge}.
 */
final class DodgeMath {
  /** Utility class; not instantiable. */
  private DodgeMath() {}

  /**
   * Computes the 2D dot product {@code a.x * b.x + a.y * b.y}.
   *
   * @param a first vector
   * @param b second vector
   * @return scalar dot product
   */
  static double dot(Translation2d a, Translation2d b) {
    return a.getX() * b.getX() + a.getY() * b.getY();
  }

  /**
   * Computes planar speed magnitude {@code sqrt(vx^2 + vy^2)}, in m/s.
   *
   * @param vx X velocity component, in m/s
   * @param vy Y velocity component, in m/s
   * @return speed magnitude, in m/s
   */
  static double speedNorm(double vx, double vy) {
    return Math.hypot(vx, vy);
  }

  /**
   * Evaluates the smooth sine-squared lateral cut profile {@code targetOffset * sin^2(phaseRad)}.
   *
   * @param targetOffsetMeters peak lateral dodge offset, in meters
   * @param phaseRad arc phase in {@code [0, pi]} (or {@code [0, pi/2]} from standstill), in radians
   * @return lateral target displacement along the dodge axis, in meters
   */
  static double lateralTargetMeters(double targetOffsetMeters, double phaseRad) {
    double sinPhi = Math.sin(phaseRad);
    return targetOffsetMeters * sinPhi * sinPhi;
  }

  /**
   * Computes the closed-loop lateral velocity command combining velocity feedforward, tapered
   * acceleration lead, and proportional cross-track feedback.
   *
   * @param targetOffsetMeters peak lateral dodge offset, in meters
   * @param phaseRad current arc phase, in radians
   * @param endPhi terminal phase ({@code pi} or {@code pi/2}), in radians
   * @param phiDot phase angular rate, in rad/s
   * @param arcInFlight {@code true} while phase has not reached {@code endPhi}
   * @param latErr lateral position error (target minus measured), in meters
   * @param lateralKp proportional lateral position gain, in (m/s)/m
   * @param maxModuleSpeedMps chassis maximum wheel speed, in m/s
   * @return clamped lateral velocity command, in m/s
   */
  static double lateralSpeedCommand(
      double targetOffsetMeters,
      double phaseRad,
      double endPhi,
      double phiDot,
      boolean arcInFlight,
      double latErr,
      double lateralKp,
      double maxModuleSpeedMps) {
    double vLatFf = arcInFlight ? (targetOffsetMeters * phiDot * Math.sin(2.0 * phaseRad)) : 0.0;
    double aLatFf =
        arcInFlight ? (2.0 * targetOffsetMeters * phiDot * phiDot * Math.cos(2.0 * phaseRad)) : 0.0;
    double endTaper = MathUtil.clamp((endPhi - phaseRad) / (0.15 * endPhi), 0.0, 1.0);
    return MathUtil.clamp(
        vLatFf + 0.045 * endTaper * aLatFf + lateralKp * latErr,
        -0.92 * maxModuleSpeedMps,
        0.92 * maxModuleSpeedMps);
  }

  /**
   * Modulates forward velocity along the travel line to leave tire grip for lateral acceleration,
   * or holds the standstill origin line.
   *
   * @param movingAlongLine {@code true} when dodging while translating, {@code false} from rest
   * @param baseForwardSpeedMps nominal forward cruise speed along travel line, in m/s
   * @param vLatCmd commanded lateral dodge velocity, in m/s
   * @param maxModuleSpeedMps chassis maximum wheel speed, in m/s
   * @param relField current position relative to dodge origin in field frame, in meters
   * @param lineDirField unit forward travel direction in field frame
   * @return forward velocity command along {@code lineDirField}, in m/s
   */
  static double forwardSpeedCommand(
      boolean movingAlongLine,
      double baseForwardSpeedMps,
      double vLatCmd,
      double maxModuleSpeedMps,
      Translation2d relField,
      Translation2d lineDirField) {
    if (movingAlongLine) {
      double latFrac = MathUtil.clamp(Math.abs(vLatCmd) / maxModuleSpeedMps, 0.0, 0.88);
      return baseForwardSpeedMps * Math.sqrt(Math.max(0.20, 1.0 - 0.70 * latFrac * latFrac));
    }
    double fwdPos = dot(relField, lineDirField);
    return MathUtil.clamp(-4.0 * fwdPos, -1.5, 1.5);
  }

  /**
   * Evaluates the smooth raised-cosine yaw sweep over normalized arc progress in {@code [0, 1]}.
   *
   * @param spinSign spin direction ({@code +1} CCW, {@code -1} CW)
   * @param targetYawSweep total yaw sweep magnitude ({@code pi} or {@code pi/2}), in radians
   * @param progress normalized arc progress in {@code [0, 1]}
   * @return target unwrapped yaw change since arc start, in radians
   */
  static double targetYawRadians(double spinSign, double targetYawSweep, double progress) {
    return spinSign * targetYawSweep * 0.5 * (1.0 - Math.cos(Math.PI * progress));
  }

  /**
   * Evaluates the analytical yaw angular velocity feedforward along the raised-cosine yaw sweep.
   *
   * @param spinSign spin direction ({@code +1} CCW, {@code -1} CW)
   * @param targetYawSweep total yaw sweep magnitude, in radians
   * @param endPhi terminal arc phase, in radians
   * @param phiDot arc phase rate, in rad/s
   * @param progress normalized arc progress in {@code [0, 1]}
   * @param arcInFlight {@code true} while phase has not reached {@code endPhi}
   * @return yaw rate feedforward, in rad/s
   */
  static double yawRateFeedforward(
      double spinSign,
      double targetYawSweep,
      double endPhi,
      double phiDot,
      double progress,
      boolean arcInFlight) {
    if (!arcInFlight) {
      return 0.0;
    }
    return spinSign
        * targetYawSweep
        * 0.5
        * (Math.PI / endPhi)
        * phiDot
        * Math.sin(Math.PI * progress);
  }

  /**
   * Maps peak stick deflection into lateral dodge width with a cubic curve favoring short dodges.
   *
   * @param peakFlickFrac peak normalized stick deflection in {@code [0, 1]}
   * @param triggerFlickFrac flick threshold in {@code [0.05, 0.65]}
   * @param minDodgeMeters minimum dodge width, in meters
   * @param maxDodgeMeters maximum dodge width at {@code >= 90%} deflection, in meters
   * @return target lateral offset, in meters
   */
  static double targetOffsetFromFlick(
      double peakFlickFrac, double triggerFlickFrac, double minDodgeMeters, double maxDodgeMeters) {
    double trig = MathUtil.clamp(triggerFlickFrac, 0.05, 0.65);
    double normMag = MathUtil.clamp((peakFlickFrac - trig) / Math.max(0.05, 0.90 - trig), 0.0, 1.0);
    double widthFraction = normMag * normMag * normMag;
    double minH = Math.min(minDodgeMeters, maxDodgeMeters);
    double maxH = Math.max(minDodgeMeters, maxDodgeMeters);
    return minH + widthFraction * (maxH - minH);
  }

  /**
   * Sizes arc duration from peak lateral offset, lateral acceleration budget, and wheel speed.
   *
   * @param targetOffsetMeters peak lateral dodge offset, in meters
   * @param lateralAccelBudgetMps2 effective lateral acceleration budget, in m/s^2
   * @param maxModuleSpeedMps chassis maximum wheel speed, in m/s
   * @param movingAlongLine {@code true} for full 180-deg out-and-back arc, {@code false} for 90-deg
   * @return physical arc duration, in seconds
   */
  static double arcDurationSeconds(
      double targetOffsetMeters,
      double lateralAccelBudgetMps2,
      double maxModuleSpeedMps,
      boolean movingAlongLine) {
    double accel = Math.max(3.0, lateralAccelBudgetMps2);
    double halfDuration =
        Math.max(
            2.05 * Math.sqrt(targetOffsetMeters / accel),
            (Math.PI * targetOffsetMeters) / (1.55 * maxModuleSpeedMps));
    return movingAlongLine ? (2.0 * halfDuration) : halfDuration;
  }

  /**
   * Picks dodge side sign ({@code +1} left of travel line, {@code -1} right) from flick projection
   * with field-center tie-breaking when flicking nearly parallel to travel direction.
   *
   * @param proj dot product of unit flick vector with left-normal of travel line
   * @param leftNormalY Y component of the travel line's left-normal vector
   * @param originY current robot field Y coordinate, in meters
   * @param fieldWidthMeters total field width, in meters
   * @return {@code +1.0} for left juke or {@code -1.0} for right juke
   */
  static double chooseJukeSign(
      double proj, double leftNormalY, double originY, double fieldWidthMeters) {
    if (Math.abs(proj) > 0.08) {
      return Math.signum(proj);
    }
    double toCenterY = (0.5 * fieldWidthMeters) - originY;
    return (leftNormalY * toCenterY >= 0.0) ? 1.0 : -1.0;
  }
}
