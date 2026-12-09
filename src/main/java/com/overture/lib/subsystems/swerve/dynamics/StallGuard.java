// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private sustained wall-stall detector that temporarily caps drivetrain supply current
 * budget when commanded speed stays high while measured chassis speed stays near zero.
 */
final class StallGuard {
  private static final double kCommandSpeedThresholdMps = 1.0;
  private static final double kMeasuredSpeedThresholdMps = 0.25;
  private static final double kDurationTriggerSeconds = 0.25;
  private static final double kSupplyBudgetCapAmps = 55.0;

  private double stallDurationSeconds = 0.0;

  /** Constructs a stall guard with zero elapsed stall duration. */
  StallGuard() {}

  /** Resets the elapsed wall-stall timer (for example, when entering X-mode). */
  void reset() {
    stallDurationSeconds = 0.0;
  }

  /**
   * Advances the stall timer and returns {@code baseBudgetA} capped to {@code 75 A} once a wall
   * stall persists beyond {@code 0.35 s}.
   *
   * @param baseBudgetA live battery supply-current budget, in amps
   * @param desiredSpeeds requested robot-relative chassis velocities
   * @param measuredSpeeds measured robot-relative chassis velocities
   * @param dtSeconds elapsed step period, in seconds
   * @return effective supply-current budget after stall protection, in amps
   */
  double applyBudgetCap(
      double baseBudgetA,
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds measuredSpeeds,
      double dtSeconds) {
    double measSpeed =
        TractionMath.norm(measuredSpeeds.vxMetersPerSecond, measuredSpeeds.vyMetersPerSecond);
    double desSpeed =
        TractionMath.norm(desiredSpeeds.vxMetersPerSecond, desiredSpeeds.vyMetersPerSecond);
    if (desSpeed > kCommandSpeedThresholdMps && measSpeed < kMeasuredSpeedThresholdMps) {
      stallDurationSeconds += dtSeconds;
    } else {
      stallDurationSeconds = 0.0;
    }
    return stallDurationSeconds >= kDurationTriggerSeconds
        ? Math.min(baseBudgetA, kSupplyBudgetCapAmps)
        : baseBudgetA;
  }
}
