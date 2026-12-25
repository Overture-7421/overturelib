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
  // Carpet friction bounds and persistence thresholds.
  private static final double kMinMu = 0.55;
  private static final double kMaxMu = 1.45;
  private static final double kMinPersistedMu = 0.65;
  private static final double kMaxPersistedMu = 1.30;
  private static final double kDownwardAlpha = 0.12;
  private static final double kMinPersistDriveMeters = 20.0;
  private static final double kMinNormalLoadN = 40.0;
  private static final double kMinWheelSpeedMps = 0.35;

  // Individual-wheel slip & TCS trim parameters.
  private static final double kWheelSlipMinMarginMps = 0.30;
  private static final double kWheelSlipMedianFraction = 0.22;
  private static final double kWheelTcsMinScale = 0.75;
  private static final double kWheelTcsDropRatePerSec = 1.2;
  private static final double kWheelTcsRecoveryRatePerSec = 2.5;
  private static final double kMinMuDropSpeedMps = 0.60;
  private static final int kMinMuDropStreakLoops = 3;
  private static final double kMinMuDropForceRatio = 0.55;
  private static final double kMaxMuDropOmegaRadPerSec = 1.0;

  // Symmetric 4-wheel slip detection & upward grip recovery parameters.
  private static final double kImuAccelFilterTimeConstantSeconds = 0.03;
  private static final double kStraightLineMaxOmegaRadPerSec = 0.5;
  private static final double kSymmetricSlipForceGapMps2 = 3.5;
  private static final double kSymmetricSlipWheelAccelGapMps2 = 3.0;
  private static final double kUpwardRecoveryMinAccelMps2 = 2.5;
  private static final double kUpwardRecoveryForceMatchFraction = 0.50;
  private static final double kUpwardRecoveryMinMuRatio = 0.68;
  private static final double kUpwardRecoveryProbeHeadroom = 0.15;
  private static final double kUpwardRecoveryProbeCap = 1.12;
  private static final double kUpwardRecoveryAlpha = 0.045;
  private static final double kNoImuRecoveryMinSpeedMps = 0.80;
  private static final double kNoImuRecoveryMinAccelMps2 = 1.5;
  private static final double kNoImuRecoveryMinMuRatio = 0.65;
  private static final double kNoImuRecoveryAlpha = 0.03;

  private final ChassisProfile profile;
  private double estimatedMu;
  private final double[] wheelGripScale = {1.0, 1.0, 1.0, 1.0};
  private final boolean[] wheelSlipping = {false, false, false, false};
  private final int[] wheelSlipStreak = {0, 0, 0, 0};
  private double prevMedianSpeed = Double.NaN;
  private double filteredImuAccelMps2 = 0.0;
  private double sessionDrivenMeters = 0.0;
  private double sessionMuWeightedSum = 0.0;

  /**
   * Constructs an online grip estimator initialized to {@code profile.defaultCoF()}. Owned
   * internally by {@link DrivetrainDynamics} and usable directly in physics tests.
   *
   * @param profile physical drivetrain specification
   */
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
    double[] transSpeeds = computeWheelTranslationalSpeeds(measuredStates, gyroOmegaRadPerSec);
    double medianSpeed = medianOfFour(transSpeeds);
    double wheelAccelMag =
        Double.isFinite(prevMedianSpeed) ? Math.abs(medianSpeed - prevMedianSpeed) / dt : 0.0;
    prevMedianSpeed = medianSpeed;

    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double maxCleanUtil =
        updatePerWheelSlipAndTcs(
            transSpeeds,
            medianSpeed,
            driveStatorCurrentsA,
            normalLoadsN,
            gyroOmegaRadPerSec,
            newtonsPerAmp,
            dt);

    updateMuFromImuOrCleanLoad(
        measuredStates,
        driveStatorCurrentsA,
        newtonsPerAmp,
        gyroOmegaRadPerSec,
        medianSpeed,
        wheelAccelMag,
        imuAccelMagMps2,
        maxCleanUtil,
        dt);

    estimatedMu = Math.clamp(estimatedMu, kMinMu, kMaxMu);
    recordSessionGripSample(medianSpeed, dt);
  }

  /** Updates IMU acceleration filter and runs symmetric-slip or clean-load mu recovery. */
  private void updateMuFromImuOrCleanLoad(
      SwerveModuleVelocity[] measuredStates,
      double[] driveStatorCurrentsA,
      double newtonsPerAmp,
      double gyroOmegaRadPerSec,
      double medianSpeed,
      double wheelAccelMag,
      double imuAccelMagMps2,
      double maxCleanUtil,
      double dt) {
    boolean anySlip = isAnyWheelSlipping();
    boolean hasImu = Double.isFinite(imuAccelMagMps2);
    if (hasImu) {
      double imuAlpha = Math.clamp(dt / (kImuAccelFilterTimeConstantSeconds + dt), 0.20, 0.65);
      filteredImuAccelMps2 += imuAlpha * (Math.max(0.0, imuAccelMagMps2) - filteredImuAccelMps2);
    }
    if (!anySlip && hasImu) {
      updateSymmetricSlipAndImuRecovery(
          measuredStates,
          driveStatorCurrentsA,
          newtonsPerAmp,
          gyroOmegaRadPerSec,
          medianSpeed,
          wheelAccelMag,
          imuAccelMagMps2);
    } else if (!anySlip && !hasImu) {
      applyNoImuRecovery(medianSpeed, wheelAccelMag, maxCleanUtil);
    }
  }

  /** Gently recovers carpet {@code mu} without an IMU when clean high-acceleration loads agree. */
  private void applyNoImuRecovery(double medianSpeed, double wheelAccelMag, double maxCleanUtil) {
    if (medianSpeed > kNoImuRecoveryMinSpeedMps
        && wheelAccelMag > kNoImuRecoveryMinAccelMps2
        && maxCleanUtil > kNoImuRecoveryMinMuRatio * estimatedMu) {
      double targetMu = Math.clamp(maxCleanUtil + 0.05, kMinMu, kMaxMu);
      if (targetMu > estimatedMu) {
        estimatedMu += kNoImuRecoveryAlpha * (targetMu - estimatedMu);
      }
    }
  }

  /** Subtracts chassis rotation velocity from each wheel to isolate pure translational speed. */
  private double[] computeWheelTranslationalSpeeds(
      SwerveModuleVelocity[] measuredStates, double gyroOmegaRadPerSec) {
    double[] transSpeeds = new double[4];
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      double vmx = measuredStates[i].velocity * measuredStates[i].angle.getCos();
      double vmy = measuredStates[i].velocity * measuredStates[i].angle.getSin();
      double rotX = -gyroOmegaRadPerSec * loc.getY();
      double rotY = gyroOmegaRadPerSec * loc.getX();
      transSpeeds[i] = TractionMath.norm(vmx - rotX, vmy - rotY);
    }
    return transSpeeds;
  }

  /** Returns the average of the two middle elements of a 4-element array. */
  private static double medianOfFour(double[] values) {
    double[] sorted = values.clone();
    Arrays.sort(sorted);
    return 0.5 * (sorted[1] + sorted[2]);
  }

  /**
   * Detects per-wheel slip against median translational speed, trims slipping wheels immediately,
   * lowers carpet mu on sustained wheelspin, and returns the highest clean wheel force/load ratio.
   */
  private double updatePerWheelSlipAndTcs(
      double[] transSpeeds,
      double medianSpeed,
      double[] driveStatorCurrentsA,
      double[] normalLoadsN,
      double gyroOmegaRadPerSec,
      double newtonsPerAmp,
      double dt) {
    double maxCleanUtil = 0.0;
    double threshold = Math.max(kWheelSlipMinMarginMps, kWheelSlipMedianFraction * medianSpeed);
    for (int i = 0; i < 4; i++) {
      double excessSpeed = transSpeeds[i] - medianSpeed;
      boolean slipping = medianSpeed > kMinWheelSpeedMps && Math.abs(excessSpeed) > threshold;
      wheelSlipping[i] = slipping;
      double loadN = normalLoadsN[i];
      double wheelForceN = Math.abs(driveStatorCurrentsA[i]) * newtonsPerAmp;
      if (slipping) {
        handleSlippingWheel(
            i, excessSpeed > threshold, medianSpeed, gyroOmegaRadPerSec, loadN, wheelForceN, dt);
      } else {
        wheelSlipStreak[i] = 0;
        wheelGripScale[i] = Math.min(1.0, wheelGripScale[i] + kWheelTcsRecoveryRatePerSec * dt);
        if (loadN > kMinNormalLoadN && wheelForceN > 20.0) {
          maxCleanUtil = Math.max(maxCleanUtil, wheelForceN / loadN);
        }
      }
    }
    return maxCleanUtil;
  }

  /** Applies per-wheel TCS trim and lowers global mu only on gentle-arc sustained wheelspin. */
  private void handleSlippingWheel(
      int i,
      boolean spinningUp,
      double medianSpeed,
      double gyroOmegaRadPerSec,
      double loadN,
      double wheelForceN,
      double dt) {
    wheelSlipStreak[i]++;
    wheelGripScale[i] =
        Math.max(kWheelTcsMinScale, wheelGripScale[i] - kWheelTcsDropRatePerSec * dt);
    if (shouldDropMuOnWheelspin(
        spinningUp, medianSpeed, wheelSlipStreak[i], gyroOmegaRadPerSec, loadN, wheelForceN)) {
      double observedMu = Math.clamp(wheelForceN / loadN, kMinMu, kMaxMu);
      if (observedMu < estimatedMu) {
        estimatedMu += kDownwardAlpha * (observedMu - estimatedMu);
      }
    }
  }

  /**
   * Returns true only on sustained straight/gentle-arc wheelspin under torque; high-yaw cornering
   * carries orthogonal lateral tire force outside longitudinal stator current.
   */
  private static boolean shouldDropMuOnWheelspin(
      boolean wheelSpinningUp,
      double medianSpeed,
      int slipStreak,
      double gyroOmegaRadPerSec,
      double loadN,
      double wheelForceN) {
    return wheelSpinningUp
        && medianSpeed > kMinMuDropSpeedMps
        && slipStreak >= kMinMuDropStreakLoops
        && Math.abs(gyroOmegaRadPerSec) <= kMaxMuDropOmegaRadPerSec
        && loadN > kMinNormalLoadN
        && wheelForceN > kMinMuDropForceRatio * loadN;
  }

  /**
   * Uses IMU acceleration to catch symmetric 4-wheel slip (downward mu) and corroborate sustained
   * high-grip maneuvers (upward mu recovery without inflating on wall stalls or bumps).
   */
  private void updateSymmetricSlipAndImuRecovery(
      SwerveModuleVelocity[] measuredStates,
      double[] driveStatorCurrentsA,
      double newtonsPerAmp,
      double gyroOmegaRadPerSec,
      double medianSpeed,
      double wheelAccelMag,
      double imuAccelMagMps2) {
    double totalAbsTireForceN = 0.0;
    double sumFx = 0.0;
    double sumFy = 0.0;
    for (int i = 0; i < 4; i++) {
      double fSigned = driveStatorCurrentsA[i] * newtonsPerAmp;
      totalAbsTireForceN += Math.abs(fSigned);
      sumFx += fSigned * measuredStates[i].angle.getCos();
      sumFy += fSigned * measuredStates[i].angle.getSin();
    }

    double cleanImuAccel = Math.max(0.0, imuAccelMagMps2);
    boolean symmetricSlip =
        detectSymmetricSlip(
            sumFx, sumFy, gyroOmegaRadPerSec, medianSpeed, wheelAccelMag, cleanImuAccel);
    if (!symmetricSlip) {
      applyImuUpwardRecovery(totalAbsTireForceN, gyroOmegaRadPerSec, medianSpeed);
    }
  }

  /** Lowers {@code estimatedMu} if straight-line motor force and wheel accel exceed IMU accel. */
  private boolean detectSymmetricSlip(
      double sumFx,
      double sumFy,
      double gyroOmegaRadPerSec,
      double medianSpeed,
      double wheelAccelMag,
      double cleanImuAccel) {
    if (Math.abs(gyroOmegaRadPerSec) >= kStraightLineMaxOmegaRadPerSec
        || medianSpeed <= kMinWheelSpeedMps) {
      return false;
    }
    double expectedAccel = TractionMath.norm(sumFx, sumFy) / profile.massKg();
    double imuMu = cleanImuAccel / ChassisProfile.kGravityMps2;
    if (expectedAccel > cleanImuAccel + kSymmetricSlipForceGapMps2
        && wheelAccelMag > cleanImuAccel + kSymmetricSlipWheelAccelGapMps2
        && imuMu < estimatedMu) {
      estimatedMu += kDownwardAlpha * (Math.clamp(imuMu, kMinMu, kMaxMu) - estimatedMu);
      return true;
    }
    return false;
  }

  /** Recovers {@code estimatedMu} upward when sustained IMU accel is corroborated by tire force. */
  private void applyImuUpwardRecovery(
      double totalAbsTireForceN, double gyroOmegaRadPerSec, double medianSpeed) {
    double sustainedAccel = filteredImuAccelMps2;
    double sustainedMu = sustainedAccel / ChassisProfile.kGravityMps2;
    double centripetalForceN = profile.massKg() * Math.abs(gyroOmegaRadPerSec) * medianSpeed;
    boolean forceCorroborated =
        (totalAbsTireForceN + centripetalForceN)
            >= kUpwardRecoveryForceMatchFraction * profile.massKg() * sustainedAccel;
    if (medianSpeed > kMinWheelSpeedMps
        && sustainedAccel > kUpwardRecoveryMinAccelMps2
        && forceCorroborated
        && sustainedMu > kUpwardRecoveryMinMuRatio * estimatedMu) {
      double probeTarget =
          Math.max(
              sustainedMu + 0.04,
              Math.min(kUpwardRecoveryProbeCap, sustainedMu + kUpwardRecoveryProbeHeadroom));
      double targetMu = Math.clamp(probeTarget, kMinMu, kMaxMu);
      if (targetMu > estimatedMu) {
        estimatedMu += kUpwardRecoveryAlpha * (targetMu - estimatedMu);
      }
    }
  }

  /** Accumulates distance-weighted grip samples for cross-match persistence on disable. */
  private void recordSessionGripSample(double medianSpeed, double dt) {
    if (medianSpeed > kMinWheelSpeedMps) {
      double distStep = medianSpeed * dt;
      sessionDrivenMeters += distStep;
      sessionMuWeightedSum += estimatedMu * distStep;
    }
  }

  /**
   * Seeds the current grip estimate (for example, from persisted {@code Preferences} at boot),
   * clamped to the safe persisted range {@code [0.65, 1.30]}.
   *
   * @param mu starting coefficient of friction to seed
   */
  public void setEstimatedMu(double mu) {
    if (Double.isFinite(mu)) {
      estimatedMu = Math.clamp(mu, kMinPersistedMu, kMaxPersistedMu);
    }
  }

  /**
   * Resets {@code estimatedMu} to the profile default, clears per-wheel TCS trims, and discards
   * current-session persistence samples. Call after changing tires or moving to a different floor.
   */
  public void resetEstimatedMu() {
    estimatedMu = Math.clamp(profile.defaultCoF(), kMinMu, kMaxMu);
    Arrays.fill(wheelGripScale, 1.0);
    Arrays.fill(wheelSlipping, false);
    Arrays.fill(wheelSlipStreak, 0);
    prevMedianSpeed = Double.NaN;
    filteredImuAccelMps2 = 0.0;
    sessionDrivenMeters = 0.0;
    sessionMuWeightedSum = 0.0;
  }

  /**
   * Completes the current driving session and returns the smoothed {@code mu} to persist across
   * matches ({@code 0.5 * previousSavedMu + 0.5 * sessionMeanMu}, clamped to {@code [0.65, 1.30]}),
   * or {@link Double#NaN} if the robot drove less than {@code 20 m} during the session. Called
   * automatically when the robot transitions from enabled to disabled.
   *
   * @param previousSavedMu previously persisted {@code mu}, or {@link Double#NaN} if none
   * @return updated {@code mu} to save, or {@link Double#NaN} if session distance was too short
   */
  public double finishSessionAndComputePersistedMu(double previousSavedMu) {
    double driven = sessionDrivenMeters;
    double weighted = sessionMuWeightedSum;
    sessionDrivenMeters = 0.0;
    sessionMuWeightedSum = 0.0;
    if (driven < kMinPersistDriveMeters) {
      return Double.NaN;
    }
    double sessionMean = weighted / driven;
    double blended =
        Double.isFinite(previousSavedMu)
            ? 0.5 * Math.clamp(previousSavedMu, kMinPersistedMu, kMaxPersistedMu)
                + 0.5 * sessionMean
            : sessionMean;
    return Math.clamp(blended, kMinPersistedMu, kMaxPersistedMu);
  }

  /**
   * Returns the current estimated tire-carpet coefficient of friction ({@code mu}).
   *
   * @return estimated friction coefficient {@code mu}
   */
  public double getEstimatedMu() {
    return estimatedMu;
  }

  /**
   * Returns the 4-element per-wheel traction-control trim factors in {@code [0.75, 1.0]} used to
   * temporarily scale down force on an individually slipping wheel.
   *
   * @return 4-element array of per-wheel grip multipliers (FL, FR, BL, BR)
   */
  public double[] getWheelGripScale() {
    return wheelGripScale;
  }

  /**
   * Returns whether any single wheel was flagged as slipping relative to the median wheel speed on
   * the latest update.
   *
   * @return {@code true} if at least one wheel is currently slipping
   */
  public boolean isAnyWheelSlipping() {
    return wheelSlipping[0] || wheelSlipping[1] || wheelSlipping[2] || wheelSlipping[3];
  }
}
