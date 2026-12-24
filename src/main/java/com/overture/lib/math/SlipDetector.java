// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorParam.BoolParam;
import com.overture.lib.math.PoseEstimatorParam.DoubleParam;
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

  private double prevImuWheelVx;
  private double prevImuWheelVy;
  private double imuElapsedDt;
  private double imuAccumDx;
  private double imuAccumDy;
  private double imuAccumDtheta;
  private boolean imuWheelVelInitialized;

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
    imuWheelVelInitialized = false;
    resetImuAccumulators();
    imuInitialized = false;
    filtNuAx = 0.0;
    filtNuAy = 0.0;
    filtKinematicSlipMps = 0.0;
    filtOmegaSlipRadPerSec = 0.0;
    slipMagnitude = 0.0;
    slipping = false;
  }

  /** Clears per-interval IMU accumulation state between IMU samples. */
  private void resetImuAccumulators() {
    imuElapsedDt = 0.0;
    imuAccumDx = 0.0;
    imuAccumDy = 0.0;
    imuAccumDtheta = 0.0;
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
    double stepAlpha =
        SlipMath.dtScaledSmoothing(cfg.get(DoubleParam.SLIP_FILTER_SMOOTHING), safeDt);

    filtKinematicSlipMps =
        SlipMath.lowPass(
            filtKinematicSlipMps, Math.min(rawKinSlipMps, kMaxKinematicSlipCapMps), stepAlpha);
    filtOmegaSlipRadPerSec =
        SlipMath.lowPass(
            filtOmegaSlipRadPerSec, Math.min(rawOmegaSlip, kMaxOmegaSlipCapRadPerSec), stepAlpha);

    boolean hasImu = Double.isFinite(imuAx) && Double.isFinite(imuAy);
    imuElapsedDt += safeDt;
    imuAccumDx += rawTwist.dx;
    imuAccumDy += rawTwist.dy;
    imuAccumDtheta += dtheta;
    updateImuResiduals(cfg, hasImu, wheelVx, wheelVy, imuAx, imuAy);
    blendVelocity(cfg, hasImu, rawTwist, wheelVx, wheelVy, imuAx, imuAy, omega, safeDt, out);
    fillProcessNoise(cfg, hasImu, out.fusedDx, out.fusedDy, dtheta, safeDt, outQBody);
  }

  /** Updates the low-passed IMU-minus-wheel acceleration residual over the IMU sample interval. */
  private void updateImuResiduals(
      SlipAwarePoseEstimator.Config cfg,
      boolean hasImu,
      double wheelVx,
      double wheelVy,
      double imuAx,
      double imuAy) {
    if (!hasImu) {
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
      return;
    }
    double imuDt = Math.max(imuElapsedDt, 1e-4);
    double meanWheelVx = imuAccumDx / imuDt;
    double meanWheelVy = imuAccumDy / imuDt;
    double meanOmega = imuAccumDtheta / imuDt;
    resetImuAccumulators();
    double wheelAx =
        imuWheelVelInitialized
            ? SlipMath.wheelImpliedAccelX(
                meanWheelVx, prevImuWheelVx, meanWheelVy, meanOmega, imuDt)
            : 0.0;
    double wheelAy =
        imuWheelVelInitialized
            ? SlipMath.wheelImpliedAccelY(
                meanWheelVy, prevImuWheelVy, meanWheelVx, meanOmega, imuDt)
            : 0.0;
    imuWheelVelInitialized = true;
    prevImuWheelVx = meanWheelVx;
    prevImuWheelVy = meanWheelVy;
    if (!imuInitialized) {
      resetImuFilterState(meanWheelVx, meanWheelVy);
      imuInitialized = true;
      return;
    }
    double alpha = SlipMath.dtScaledSmoothing(cfg.get(DoubleParam.SLIP_FILTER_SMOOTHING), imuDt);
    filtNuAx = SlipMath.lowPass(filtNuAx, SlipMath.clampedAccelResidual(imuAx, wheelAx), alpha);
    filtNuAy = SlipMath.lowPass(filtNuAy, SlipMath.clampedAccelResidual(imuAy, wheelAy), alpha);
    slipMagnitude = SlipMath.vectorNorm(filtNuAx, filtNuAy);
  }

  /** Seeds IMU-fused velocity and zeroes acceleration residual filters on first IMU frame. */
  private void resetImuFilterState(double wheelVx, double wheelVy) {
    imuFusedVx = wheelVx;
    imuFusedVy = wheelVy;
    resetImuAccumulators();
    filtNuAx = 0.0;
    filtNuAy = 0.0;
    slipMagnitude = 0.0;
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
        || !cfg.get(BoolParam.IMU_VELOCITY_BLEND_ENABLED)
        || slipMagnitude < cfg.get(DoubleParam.IMU_BLEND_THRESHOLD_MPS2)) {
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
            cfg.get(DoubleParam.IMU_BLEND_THRESHOLD_MPS2),
            cfg.get(DoubleParam.IMU_BLEND_WHEEL_TRUST_FALLOFF),
            cfg.get(DoubleParam.IMU_BLEND_MIN_WHEEL_TRUST),
            cfg.get(DoubleParam.IMU_BLEND_MAX_WHEEL_TRUST));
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
    double dtScale = SlipMath.dtNoiseScale(safeDt);
    SlipMath.fillBaseOdometryNoise(
        fusedDx,
        fusedDy,
        dtheta,
        cfg.get(DoubleParam.ODOMETRY_POSITION_NOISE_M) * dtScale,
        cfg.get(DoubleParam.ODOMETRY_DISTANCE_NOISE),
        cfg.get(DoubleParam.ODOMETRY_HEADING_NOISE_RAD) * dtScale,
        cfg.get(DoubleParam.ODOMETRY_TURN_NOISE),
        outQBody);
    applySlipInflation(cfg, hasImu, safeDt, outQBody);
  }

  /** Evaluates slip channels and inflates directional and isotropic process noise when active. */
  private void applySlipInflation(
      SlipAwarePoseEstimator.Config cfg, boolean hasImu, double safeDt, double[] outQBody) {
    double imuExcess =
        hasImu
            ? Math.max(0.0, slipMagnitude - cfg.get(DoubleParam.SLIP_REACTION_THRESHOLD_MPS2))
            : 0.0;
    double excess =
        SlipMath.computeCombinedSlipExcess(
            imuExcess,
            filtKinematicSlipMps,
            cfg.get(DoubleParam.SLIP_KINEMATIC_THRESHOLD_MPS),
            filtOmegaSlipRadPerSec,
            cfg.get(DoubleParam.SLIP_GYRO_OMEGA_THRESHOLD_RPS));
    slipping = excess > 0.0;
    if (slipping) {
      PoseFilterMath.addSlipProcessNoise(
          outQBody,
          filtNuAx,
          filtNuAy,
          safeDt,
          cfg.get(DoubleParam.SLIP_ALONG_GAIN),
          imuExcess,
          cfg.get(DoubleParam.SLIP_ISOTROPIC_NOISE_M) * excess,
          cfg.get(DoubleParam.SLIP_HEADING_NOISE_RAD) * excess);
    }
  }
}
