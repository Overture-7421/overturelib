// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import java.util.Arrays;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Online tire-carpet grip (coefficient of friction {@code mu}) estimator and per-wheel traction
 * control (TCS) trim.
 *
 * <p>Uses median wheel translation speed (rather than min/max ratio) so both acceleration spin-up
 * and braking lock-up identify the actually slipping wheel, combined with IMU linear acceleration
 * to catch symmetric 4-wheel slip.
 */
public final class GripEstimator {
  private static final double kMinMu = 0.55;
  private static final double kMaxMu = 1.45;
  private static final double kMinNormalLoadN = 40.0;
  private static final double kMinWheelSpeedMps = 0.35;

  private final ChassisProfile profile;
  private double estimatedMu;
  private final double[] wheelGripScale = {1.0, 1.0, 1.0, 1.0};
  private final boolean[] wheelSlipping = {false, false, false, false};
  private final int[] wheelSlipStreak = {0, 0, 0, 0};

  public GripEstimator(ChassisProfile profile) {
    this.profile = profile;
    this.estimatedMu = Math.clamp(profile.defaultCoF(), kMinMu, kMaxMu);
  }

  /**
   * Updates the online {@code mu} estimate and per-wheel traction trims.
   *
   * @param measuredStates measured module velocities (FL, FR, BL, BR)
   * @param driveStatorCurrentsA measured drive motor stator currents in amps (length 4)
   * @param normalLoadsN current estimated normal loads in Newtons (length 4)
   * @param gyroOmegaRadPerSec measured chassis yaw rate in rad/s
   * @param imuAccelMagMps2 magnitude of robot-frame horizontal IMU acceleration ({@code NaN} if
   *     unavailable)
   * @param dtSeconds loop period in seconds
   */
  public void update(
      SwerveModuleVelocity[] measuredStates,
      double[] driveStatorCurrentsA,
      double[] normalLoadsN,
      double gyroOmegaRadPerSec,
      double imuAccelMagMps2,
      double dtSeconds) {
    double dt = Math.clamp(dtSeconds, 1e-3, 0.1);
    double[] transSpeeds = new double[4];
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      double vmx = measuredStates[i].velocity * measuredStates[i].angle.getCos();
      double vmy = measuredStates[i].velocity * measuredStates[i].angle.getSin();
      double rotX = -gyroOmegaRadPerSec * loc.getY();
      double rotY = gyroOmegaRadPerSec * loc.getX();
      transSpeeds[i] = Math.hypot(vmx - rotX, vmy - rotY);
    }

    double[] sorted = transSpeeds.clone();
    Arrays.sort(sorted);
    double medianSpeed = 0.5 * (sorted[1] + sorted[2]);

    boolean anySlip = false;
    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double maxCleanUtil = 0.0;

    for (int i = 0; i < 4; i++) {
      double excessSpeed = transSpeeds[i] - medianSpeed;
      double diff = Math.abs(excessSpeed);
      double threshold = Math.max(0.30, 0.22 * medianSpeed);
      boolean slipping = medianSpeed > kMinWheelSpeedMps && diff > threshold;
      boolean wheelSpinningUp = medianSpeed > kMinWheelSpeedMps && excessSpeed > threshold;
      wheelSlipping[i] = slipping;

      double loadN = normalLoadsN[i];
      double wheelForceN = Math.abs(driveStatorCurrentsA[i]) * newtonsPerAmp;

      if (slipping) {
        anySlip = true;
        wheelSlipStreak[i]++;
        // Immediate TCS trim on the slipping wheel
        wheelGripScale[i] = Math.max(0.75, wheelGripScale[i] - 1.2 * dt);
        // Only lower carpet mu on sustained wheelspin (>= 3 loops) under real torque,
        // never on a 1-loop bump or game-piece hit.
        if (wheelSpinningUp
            && wheelSlipStreak[i] >= 3
            && loadN > kMinNormalLoadN
            && wheelForceN > 0.55 * loadN) {
          double observedMu = Math.clamp(wheelForceN / loadN, kMinMu, kMaxMu);
          if (observedMu < estimatedMu) {
            estimatedMu += 0.05 * (observedMu - estimatedMu);
          }
        }
      } else {
        wheelSlipStreak[i] = 0;
        // Smooth recovery back to 1.0 once wheel regains traction
        wheelGripScale[i] = Math.min(1.0, wheelGripScale[i] + 2.5 * dt);
        if (loadN > kMinNormalLoadN && wheelForceN > 20.0) {
          maxCleanUtil = Math.max(maxCleanUtil, wheelForceN / loadN);
        }
      }
    }

    // Symmetric 4-wheel slip check using IMU acceleration (only during nearly straight-line motion
    // so yaw-torque wheel forces cannot be mistaken for linear wheelspin).
    if (!anySlip
        && Math.abs(gyroOmegaRadPerSec) < 0.5
        && Double.isFinite(imuAccelMagMps2)
        && imuAccelMagMps2 > 2.0) {
      double imuMu = imuAccelMagMps2 / ChassisProfile.kGravityMps2;
      double sumFx = 0.0;
      double sumFy = 0.0;
      for (int i = 0; i < 4; i++) {
        double f = driveStatorCurrentsA[i] * newtonsPerAmp;
        sumFx += f * measuredStates[i].angle.getCos();
        sumFy += f * measuredStates[i].angle.getSin();
      }
      double expectedAccel = Math.hypot(sumFx, sumFy) / profile.massKg();
      if (expectedAccel > imuAccelMagMps2 + 3.0 && imuMu < estimatedMu) {
        estimatedMu += 0.05 * (Math.clamp(imuMu, kMinMu, kMaxMu) - estimatedMu);
      } else if (imuMu > 0.70 * estimatedMu) {
        double targetMu = Math.clamp(imuMu + 0.12, kMinMu, kMaxMu);
        if (targetMu > estimatedMu) {
          estimatedMu += 0.02 * (targetMu - estimatedMu);
        }
      }
    } else if (!anySlip && maxCleanUtil > 0.70 * estimatedMu) {
      double targetMu = Math.clamp(maxCleanUtil + 0.10, kMinMu, kMaxMu);
      if (targetMu > estimatedMu) {
        estimatedMu += 0.015 * (targetMu - estimatedMu);
      }
    }

    estimatedMu = Math.clamp(estimatedMu, kMinMu, kMaxMu);
  }

  public double getEstimatedMu() {
    return estimatedMu;
  }

  public double[] getWheelGripScale() {
    return wheelGripScale;
  }

  public boolean isAnyWheelSlipping() {
    return wheelSlipping[0] || wheelSlipping[1] || wheelSlipping[2] || wheelSlipping[3];
  }
}
