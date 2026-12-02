// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;

/**
 * Wrapped PD + target-rate feedforward heading controller.
 *
 * <p>Deliberately avoids an internal {@code ProfiledPIDController}: angular acceleration is bounded
 * physically by {@link com.overture.lib.subsystems.swerve.dynamics.SwerveSetpointGenerator}, so a
 * separate trapezoid profile can never wind up or desync when traction or battery limits engage.
 */
public final class HeadingController {
  private final double kP;
  private final double kD;
  private final double maxOmegaRadPerSec;
  private final double toleranceRadians;

  /**
   * Creates a heading controller with responsive FRC defaults (kP=6.0, kD=0.4, max=9 rad/s, 1 deg).
   */
  public HeadingController() {
    this(6.0, 0.4, 9.0, Units.degreesToRadians(1.0));
  }

  public HeadingController(
      double kP, double kD, double maxOmegaRadPerSec, double toleranceRadians) {
    this.kP = Math.max(0.0, kP);
    this.kD = Math.max(0.0, kD);
    this.maxOmegaRadPerSec = Math.max(0.5, maxOmegaRadPerSec);
    this.toleranceRadians = Math.max(0.0, toleranceRadians);
  }

  /**
   * Computes the commanded chassis angular velocity (rad/s) to track {@code targetHeading} with an
   * optional moving-target angular-rate feedforward.
   */
  public double calculate(
      Rotation2d currentHeading,
      double measuredOmegaRadPerSec,
      Rotation2d targetHeading,
      double targetOmegaFeedforwardRadPerSec) {
    double errorRad = MathUtil.angleModulus(targetHeading.minus(currentHeading).getRadians());
    if (Math.abs(errorRad) <= toleranceRadians
        && Math.abs(targetOmegaFeedforwardRadPerSec) < 1e-3) {
      return 0.0;
    }
    double omegaError = targetOmegaFeedforwardRadPerSec - measuredOmegaRadPerSec;
    double out = kP * errorRad + kD * omegaError + targetOmegaFeedforwardRadPerSec;
    return MathUtil.clamp(out, -maxOmegaRadPerSec, maxOmegaRadPerSec);
  }

  public double calculate(
      Rotation2d currentHeading, double measuredOmegaRadPerSec, Rotation2d targetHeading) {
    return calculate(currentHeading, measuredOmegaRadPerSec, targetHeading, 0.0);
  }
}
