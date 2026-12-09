// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Twist2d;

/**
 * Package-private slip detector, optional IMU velocity blender, and odometry process-noise builder
 * owned by {@link SlipAwarePoseEstimator}.
 */
final class SlipDetector {
  private static final double kMaxKinematicSlipCapMps = 10.0;
  private static final double kMaxOmegaSlipCapRadPerSec = 15.0;

  /** Reusable per-step output carrying fused body displacement for propagation. */
  static final class StepOutput {
    double fusedDx;
    double fusedDy;

    /** Constructs a zeroed step-output container. */
    StepOutput() {}
  }

  private double prevWheelVx;
  private double prevWheelVy;
  private boolean wheelVelInitialized;

  private double imuFusedVx;
  private double imuFusedVy;
  private double filtNuAx;
  private double filtNuAy;
  private double filtKinematicSlipMps;
  private double filtOmegaSlipRadPerSec;
  private boolean imuInitialized;
  private double slipMagnitude;
  private boolean slipping;

  /** Constructs a freshly initialized slip detector with zeroed filters. */
  SlipDetector() {}

  /** Resets all velocity differentiation, IMU residual, and kinematic slip filters. */
  void reset() {
    wheelVelInitialized = false;
    imuInitialized = false;
    filtNuAx = 0.0;
    filtNuAy = 0.0;
    filtKinematicSlipMps = 0.0;
    filtOmegaSlipRadPerSec = 0.0;
    slipMagnitude = 0.0;
    slipping = false;
  }

  /**
   * Returns the filtered IMU-minus-wheel acceleration residual magnitude, in m/s^2.
   *
   * @return slip residual magnitude in m/s^2
   */
  double getSlipMagnitudeMetersPerSecondSquared() {
    return slipMagnitude;
  }

  /**
   * Returns whether any slip channel inflated process noise on the latest odometry step.
   *
   * @return {@code true} when slip reaction is active
   */
  boolean isSlipping() {
    return slipping;
  }

  /**
   * Updates wheel-vs-IMU and kinematic slip filters, optionally blends IMU velocity during severe
   * slip, and populates {@code outQBody} with base plus slip-inflated body-frame process noise.
   *
   * @param cfg active estimator configuration
   * @param rawTwist wheel-odometry body twist for this step (meters, radians)
   * @param dtheta gyro yaw increment for this step, in radians
   * @param rawKinSlipMps instantaneous 4-wheel kinematic residual, in m/s
   * @param rawOmegaSlip instantaneous wheel-vs-gyro angular rate residual, in rad/s
   * @param imuAx robot-frame forward IMU acceleration (m/s^2) or {@code NaN}
   * @param imuAy robot-frame leftward IMU acceleration (m/s^2) or {@code NaN}
   * @param safeDt sanitized elapsed step period, in seconds
   * @param outQBody 9-element row-major 3x3 body process-noise matrix overwritten in place
   * @param out reusable output receiving fused body displacement
   */
  void step(
      SlipAwarePoseEstimator.Config cfg,
      Twist2d rawTwist,
      double dtheta,
      double rawKinSlipMps,
      double rawOmegaSlip,
      double imuAx,
      double imuAy,
      double safeDt,
      double[] outQBody,
      StepOutput out) {
    double wheelVx = rawTwist.dx / safeDt;
    double wheelVy = rawTwist.dy / safeDt;
    double omega = dtheta / safeDt;

    double wheelAx = 0.0;
    double wheelAy = 0.0;
    if (wheelVelInitialized) {
      wheelAx = SlipMath.wheelImpliedAccelX(wheelVx, prevWheelVx, wheelVy, omega, safeDt);
      wheelAy = SlipMath.wheelImpliedAccelY(wheelVy, prevWheelVy, wheelVx, omega, safeDt);
    } else {
      wheelVelInitialized = true;
    }
    prevWheelVx = wheelVx;
    prevWheelVy = wheelVy;

    double alpha = cfg.slipFilterSmoothing;
    filtKinematicSlipMps =
        SlipMath.lowPass(
            filtKinematicSlipMps, Math.min(rawKinSlipMps, kMaxKinematicSlipCapMps), alpha);
    filtOmegaSlipRadPerSec =
        SlipMath.lowPass(
            filtOmegaSlipRadPerSec, Math.min(rawOmegaSlip, kMaxOmegaSlipCapRadPerSec), alpha);

    boolean hasImu = Double.isFinite(imuAx) && Double.isFinite(imuAy);
    updateImuResiduals(hasImu, wheelVx, wheelVy, wheelAx, wheelAy, imuAx, imuAy, alpha);
    blendVelocity(cfg, hasImu, rawTwist, wheelVx, wheelVy, imuAx, imuAy, omega, safeDt, out);
    fillProcessNoise(cfg, hasImu, out.fusedDx, out.fusedDy, dtheta, safeDt, outQBody);
  }

  /** Updates the low-passed IMU-minus-wheel acceleration residual state. */
  private void updateImuResiduals(
      boolean hasImu,
      double wheelVx,
      double wheelVy,
      double wheelAx,
      double wheelAy,
      double imuAx,
      double imuAy,
      double alpha) {
    if (!hasImu || !imuInitialized) {
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
      filtNuAx = 0.0;
      filtNuAy = 0.0;
      slipMagnitude = 0.0;
      imuInitialized = hasImu;
      return;
    }
    double nuAx = SlipMath.clampedAccelResidual(imuAx, wheelAx);
    double nuAy = SlipMath.clampedAccelResidual(imuAy, wheelAy);
    filtNuAx = SlipMath.lowPass(filtNuAx, nuAx, alpha);
    filtNuAy = SlipMath.lowPass(filtNuAy, nuAy, alpha);
    slipMagnitude = SlipMath.vectorNorm(filtNuAx, filtNuAy);
  }

  /** Blends integrated IMU velocity into body displacement when configured and slip is active. */
  private void blendVelocity(
      SlipAwarePoseEstimator.Config cfg,
      boolean hasImu,
      Twist2d rawTwist,
      double wheelVx,
      double wheelVy,
      double imuAx,
      double imuAy,
      double omega,
      double safeDt,
      StepOutput out) {
    if (!hasImu
        || !cfg.imuVelocityBlendEnabled
        || slipMagnitude < cfg.imuBlendThresholdMetersPerSecondSquared) {
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
      out.fusedDx = rawTwist.dx;
      out.fusedDy = rawTwist.dy;
      return;
    }
    double imuPredVx = SlipMath.predictImuVx(imuFusedVx, imuFusedVy, imuAx, omega, safeDt);
    double imuPredVy = SlipMath.predictImuVy(imuFusedVx, imuFusedVy, imuAy, omega, safeDt);
    double wheelTrust =
        SlipMath.computeWheelBlendTrust(
            slipMagnitude,
            cfg.imuBlendThresholdMetersPerSecondSquared,
            cfg.imuBlendWheelTrustFalloff,
            cfg.imuBlendMinWheelTrust,
            cfg.imuBlendMaxWheelTrust);
    imuFusedVx = wheelTrust * wheelVx + (1.0 - wheelTrust) * imuPredVx;
    imuFusedVy = wheelTrust * wheelVy + (1.0 - wheelTrust) * imuPredVy;
    out.fusedDx = imuFusedVx * safeDt;
    out.fusedDy = imuFusedVy * safeDt;
  }

  /** Populates base odometry process noise and delegates slip covariance inflation. */
  private void fillProcessNoise(
      SlipAwarePoseEstimator.Config cfg,
      boolean hasImu,
      double fusedDx,
      double fusedDy,
      double dtheta,
      double safeDt,
      double[] outQBody) {
    SlipMath.fillBaseOdometryNoise(
        fusedDx,
        fusedDy,
        dtheta,
        cfg.odometryPositionNoiseMeters,
        cfg.odometryDistanceNoise,
        cfg.odometryHeadingNoiseRadians,
        cfg.odometryTurnNoise,
        outQBody);
    applySlipInflation(cfg, hasImu, safeDt, outQBody);
  }

  /** Evaluates slip channels and inflates directional and isotropic process noise when active. */
  private void applySlipInflation(
      SlipAwarePoseEstimator.Config cfg, boolean hasImu, double safeDt, double[] outQBody) {
    double imuExcess =
        hasImu
            ? Math.max(0.0, slipMagnitude - cfg.slipReactionThresholdMetersPerSecondSquared)
            : 0.0;
    double excess =
        SlipMath.computeCombinedSlipExcess(
            imuExcess,
            filtKinematicSlipMps,
            cfg.slipKinematicThresholdMetersPerSecond,
            filtOmegaSlipRadPerSec,
            cfg.slipGyroOmegaThresholdRadPerSec);
    slipping = excess > 0.0;
    if (slipping) {
      PoseFilterMath.addSlipProcessNoise(
          outQBody,
          filtNuAx,
          filtNuAy,
          safeDt,
          cfg.slipAlongGain,
          imuExcess,
          cfg.slipIsotropicNoiseMeters * excess,
          cfg.slipHeadingNoiseRadians * excess);
    }
  }
}
