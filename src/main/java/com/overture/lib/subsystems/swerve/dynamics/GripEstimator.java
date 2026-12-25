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
 * and braking lock-up identify the actually slipping wheel for fast per-wheel TCS trim, while
 * global {@code estimatedMu} adapts only from straight-line IMU-corroborated acceleration and
 * braking.
 */
public final class GripEstimator {
  // Carpet friction bounds and downward adaptation rate.
  private static final double kMinMu = 0.55;
  private static final double kMaxMu = 1.45;
  private static final double kDownwardAlpha = 0.12;
  private static final double kMinWheelSpeedMps = 0.35;

  // Per-wheel slip detection & TCS trim parameters.
  private static final double kWheelSlipMinMarginMps = 0.30;
  private static final double kWheelSlipMedianFraction = 0.22;
  private static final double kWheelTcsMinScale = 0.75;
  private static final double kWheelTcsDropRatePerSec = 1.2;
  private static final double kWheelTcsRecoveryRatePerSec = 2.5;

  // Symmetric 4-wheel slip detection & IMU-corroborated upward recovery parameters.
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

  private final ChassisProfile profile;
  private double estimatedMu;
  private final double[] wheelGripScale = {1.0, 1.0, 1.0, 1.0};
  private final boolean[] wheelSlipping = {false, false, false, false};
  private double prevMedianSpeed = Double.NaN;
  private double filteredImuAccelMps2 = 0.0;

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
   * @param gyroOmegaRadPerSec measured chassis yaw rate in rad/s
   * @param imuAccelMagMps2 magnitude of robot-frame horizontal IMU acceleration ({@code NaN} if
   *     unavailable)
   * @param dtSeconds loop period in seconds
   */
  public void update(
      SwerveModuleVelocity[] measuredStates,
      double[] driveStatorCurrentsA,
      double gyroOmegaRadPerSec,
      double imuAccelMagMps2,
      double dtSeconds) {
    double dt = Math.clamp(dtSeconds, 1e-3, 0.1);
    double[] transSpeeds = computeWheelTranslationalSpeeds(measuredStates, gyroOmegaRadPerSec);
    double medianSpeed = medianOfFour(transSpeeds);
    double wheelAccelMag =
        Double.isFinite(prevMedianSpeed) ? Math.abs(medianSpeed - prevMedianSpeed) / dt : 0.0;
    prevMedianSpeed = medianSpeed;

    updatePerWheelSlipAndTcs(transSpeeds, medianSpeed, dt);
    updateMuFromImu(
        measuredStates,
        driveStatorCurrentsA,
        gyroOmegaRadPerSec,
        medianSpeed,
        wheelAccelMag,
        imuAccelMagMps2,
        dt);

    estimatedMu = Math.clamp(estimatedMu, kMinMu, kMaxMu);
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

  /** Detects per-wheel slip against median translational speed and updates TCS trims. */
  private void updatePerWheelSlipAndTcs(double[] transSpeeds, double medianSpeed, double dt) {
    double threshold = Math.max(kWheelSlipMinMarginMps, kWheelSlipMedianFraction * medianSpeed);
    for (int i = 0; i < 4; i++) {
      boolean slipping =
          medianSpeed > kMinWheelSpeedMps && Math.abs(transSpeeds[i] - medianSpeed) > threshold;
      wheelSlipping[i] = slipping;
      wheelGripScale[i] =
          slipping
              ? Math.max(kWheelTcsMinScale, wheelGripScale[i] - kWheelTcsDropRatePerSec * dt)
              : Math.min(1.0, wheelGripScale[i] + kWheelTcsRecoveryRatePerSec * dt);
    }
  }

  /**
   * Updates {@code estimatedMu} from finite horizontal IMU acceleration: detects straight-line
   * 4-wheel slip unconditionally (using median wheel accel), and recovers upward only when no
   * individual wheel is slipping and tire force corroborates sustained IMU acceleration.
   */
  private void updateMuFromImu(
      SwerveModuleVelocity[] measuredStates,
      double[] driveStatorCurrentsA,
      double gyroOmegaRadPerSec,
      double medianSpeed,
      double wheelAccelMag,
      double imuAccelMagMps2,
      double dt) {
    if (!Double.isFinite(imuAccelMagMps2)) {
      return;
    }
    double cleanImuAccel = Math.max(0.0, imuAccelMagMps2);
    double imuAlpha = Math.clamp(dt / (kImuAccelFilterTimeConstantSeconds + dt), 0.20, 0.65);
    filteredImuAccelMps2 += imuAlpha * (cleanImuAccel - filteredImuAccelMps2);

    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double totalAbsTireForceN = 0.0;
    double sumFx = 0.0;
    double sumFy = 0.0;
    for (int i = 0; i < 4; i++) {
      double fSigned = driveStatorCurrentsA[i] * newtonsPerAmp;
      totalAbsTireForceN += Math.abs(fSigned);
      sumFx += fSigned * measuredStates[i].angle.getCos();
      sumFy += fSigned * measuredStates[i].angle.getSin();
    }

    boolean symmetricSlip =
        detectSymmetricSlip(
            sumFx, sumFy, gyroOmegaRadPerSec, medianSpeed, wheelAccelMag, cleanImuAccel);
    if (!symmetricSlip && !isAnyWheelSlipping()) {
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

  /**
   * Seeds the current grip estimate, clamped to {@code [0.55, 1.45]}.
   *
   * @param mu starting coefficient of friction to seed
   */
  public void setEstimatedMu(double mu) {
    if (Double.isFinite(mu)) {
      estimatedMu = Math.clamp(mu, kMinMu, kMaxMu);
    }
  }

  /**
   * Resets {@code estimatedMu} to the profile default, clears per-wheel TCS trims, and resets
   * filter state. Call after changing tires or moving to a different floor.
   */
  public void resetEstimatedMu() {
    estimatedMu = Math.clamp(profile.defaultCoF(), kMinMu, kMaxMu);
    Arrays.fill(wheelGripScale, 1.0);
    Arrays.fill(wheelSlipping, false);
    prevMedianSpeed = Double.NaN;
    filteredImuAccelMps2 = 0.0;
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
