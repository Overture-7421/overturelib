// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;

/**
 * Package-private pure traction-circle, anti-tip, and Pareto yaw-reserve math helpers for {@link
 * SwerveSetpointGenerator}.
 */
final class TractionMath {
  private static final double kEps = 1e-6;
  private static final double kYawBrakeBias = 1.35;
  private static final double kYawAccelBias = 0.80;
  private static final double kYawReserveMinFraction = 0.35;
  private static final double kYawReserveMaxFraction = 0.98;

  /** Utility class; not instantiable. */
  private TractionMath() {}

  /**
   * Computes Euclidean norm {@code sqrt(x^2 + y^2)}.
   *
   * @param x first component
   * @param y second component
   * @return Euclidean magnitude
   */
  static double norm(double x, double y) {
    return Math.hypot(x, y);
  }

  /**
   * Rotates a planar robot-frame velocity by {@code -dTheta} into the next rotated robot frame so
   * finite differences automatically include centripetal {@code omega x v} acceleration.
   *
   * @param vx previous forward velocity, in m/s
   * @param vy previous leftward velocity, in m/s
   * @param dTheta frame rotation over {@code dt}, in radians
   * @param outVxVy 2-element output receiving {@code [rotatedVx, rotatedVy]}
   */
  static void rotateVelocityIntoNextFrame(double vx, double vy, double dTheta, double[] outVxVy) {
    double cosD = Math.cos(dTheta);
    double sinD = Math.sin(dTheta);
    outVxVy[0] = vx * cosD + vy * sinD;
    outVxVy[1] = -vx * sinD + vy * cosD;
  }

  /**
   * Computes the maximum horizontal acceleration allowed by tire friction {@code mu * g} and
   * center-of-mass anti-tip support margin.
   *
   * @param mu active tire-carpet friction coefficient
   * @param comHeightMeters center-of-mass height above floor, in meters
   * @param minSupportMarginMeters closest horizontal distance from COM to support polygon, in
   *     meters
   * @param minTipLoadFraction minimum corner load fraction reserved against tipping
   * @return maximum physical linear acceleration, in m/s^2
   */
  static double computeMaxPhysicalLinearAccel(
      double mu, double comHeightMeters, double minSupportMarginMeters, double minTipLoadFraction) {
    double maxAccel = mu * ChassisProfile.kGravityMps2;
    if (comHeightMeters > 1e-3 && minSupportMarginMeters > 1e-3) {
      double antiTipAccel =
          ChassisProfile.kGravityMps2
              * (minSupportMarginMeters / comHeightMeters)
              * (1.0 - minTipLoadFraction);
      maxAccel = Math.min(maxAccel, antiTipAccel);
    }
    return maxAccel;
  }

  /**
   * Computes the maximum spin rate around an off-center pivot that keeps centripetal acceleration
   * inside {@code reserveFraction * maxPhysicalLinearAccel}, or {@link Double#POSITIVE_INFINITY}
   * when pivot coincides with COM.
   *
   * @param maxPhysicalLinearAccel linear acceleration ceiling, in m/s^2
   * @param pivotX pivot X in robot frame, in meters
   * @param pivotY pivot Y in robot frame, in meters
   * @param comX COM X in robot frame, in meters
   * @param comY COM Y in robot frame, in meters
   * @param reserveFraction fraction of linear acceleration reserved for centripetal orbit load
   * @return maximum safe pivot angular speed, in rad/s
   */
  static double computeMaxPivotOmega(
      double maxPhysicalLinearAccel,
      double pivotX,
      double pivotY,
      double comX,
      double comY,
      double reserveFraction) {
    double rCom = Math.hypot(pivotX - comX, pivotY - comY);
    if (rCom <= 1e-3) {
      return Double.POSITIVE_INFINITY;
    }
    return Math.sqrt((reserveFraction * maxPhysicalLinearAccel) / rCom);
  }

  /**
   * Computes the largest scale {@code s in [0, 1]} such that {@code |(bx, by) + s*(dx, dy)| <=
   * cap}, solving the exact ray-circle intersection.
   *
   * @param bx base X component
   * @param by base Y component
   * @param dx delta X component
   * @param dy delta Y component
   * @param cap radius limit
   * @return feasible scale factor in {@code [0, 1]}
   */
  static double maxCircleScale(double bx, double by, double dx, double dy, double cap) {
    double a = dx * dx + dy * dy;
    if (a <= kEps * kEps) {
      return 1.0;
    }
    double b = bx * dx + by * dy;
    double c = (bx * bx + by * by) - cap * cap;
    if (a + 2.0 * b + c <= 0.0) {
      return 1.0;
    }
    if (c < 0.0) {
      double disc = Math.max(0.0, b * b - a * c);
      return MathUtil.clamp((-b + Math.sqrt(disc)) / a, 0.0, 1.0);
    }
    return b < 0.0 ? MathUtil.clamp(-b / a, 0.0, 1.0) : 0.0;
  }

  /**
   * Computes the largest scale {@code s in [0, 1]} such that {@code bPar + s * dPar <= posCap}.
   *
   * @param bPar base longitudinal component along wheel velocity
   * @param dPar delta longitudinal component along wheel velocity
   * @param posCap forward back-EMF force limit
   * @return feasible scale factor in {@code [0, 1]}
   */
  static double maxHalfPlaneScale(double bPar, double dPar, double posCap) {
    if (bPar + dPar <= posCap + kEps || dPar <= kEps) {
      return 1.0;
    }
    if (bPar <= posCap) {
      return MathUtil.clamp((posCap - bPar) / dPar, 0.0, 1.0);
    }
    return 0.0;
  }

  /**
   * Computes the demand-weighted fraction of each wheel's friction circle reserved for yaw torque
   * before linear acceleration fills the remaining grip.
   *
   * @param uLin normalized linear acceleration demand in {@code [0, 1]}
   * @param uYaw normalized angular acceleration demand in {@code [0, 1]}
   * @param hasLinearReq {@code true} when linear demand exceeds the pure-spin threshold
   * @param brakingSpin {@code true} when commanded yaw opposes current spin
   * @return yaw reserve fraction in {@code [0, 1]}
   */
  static double computeYawReserveFraction(
      double uLin, double uYaw, boolean hasLinearReq, boolean brakingSpin) {
    if (!hasLinearReq) {
      return 1.0;
    }
    if (uYaw <= 1e-4) {
      return 0.0;
    }
    double yawBias = (brakingSpin ? kYawBrakeBias : kYawAccelBias) * uYaw;
    return MathUtil.clamp(
        yawBias / Math.hypot(uLin, yawBias), kYawReserveMinFraction, kYawReserveMaxFraction);
  }
}
