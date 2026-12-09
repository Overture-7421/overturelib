// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;

/**
 * Package-private pure PTOS braking-curve and translation-derating math helpers for {@link
 * HeadingController}.
 */
final class HeadingControlMath {
  /** Utility class; not instantiable. */
  private HeadingControlMath() {}

  /**
   * Computes planar vector magnitude {@code sqrt(x^2 + y^2)}.
   *
   * @param x first component
   * @param y second component
   * @return Euclidean magnitude
   */
  static double norm(double x, double y) {
    return Math.hypot(x, y);
  }

  /**
   * Evaluates the Proximate Time-Optimal Servo (PTOS) angular-velocity feedback curve: linear
   * proportional inside {@code alphaBrake / kP^2} and square-root time-optimal outside.
   *
   * @param predErrorRad lead-predicted heading error, in radians
   * @param kP linear proportional gain, in (rad/s)/rad
   * @param alphaBrake available angular braking deceleration, in rad/s^2
   * @return feedback angular velocity command, in rad/s
   */
  static double ptosFeedbackOmega(double predErrorRad, double kP, double alphaBrake) {
    double absPred = Math.abs(predErrorRad);
    double linearBoundaryRad = alphaBrake / (kP * kP);
    if (absPred <= linearBoundaryRad) {
      return kP * predErrorRad;
    }
    double mag = Math.sqrt(2.0 * alphaBrake * (absPred - 0.5 * linearBoundaryRad));
    return Math.copySign(mag, predErrorRad);
  }

  /**
   * Computes the friction-circle translation derating factor in {@code [0.40, 1.0]} reducing
   * available angular braking deceleration during simultaneous high linear acceleration or speed.
   *
   * @param uLin normalized linear acceleration demand in {@code [0, 0.90]}
   * @param sVel normalized linear speed fraction in {@code [0, 0.92]}
   * @return angular deceleration derating multiplier in {@code [0.40, 1.0]}
   */
  static double translationBrakeScale(double uLin, double sVel) {
    return MathUtil.clamp(
        Math.sqrt(1.0 - 0.50 * uLin * uLin) * (1.0 - 0.25 * sVel * sVel), 0.40, 1.0);
  }
}
