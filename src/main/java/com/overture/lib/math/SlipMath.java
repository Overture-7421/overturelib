// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/**
 * Package-private pure math helpers for wheel-slip residual filtering, IMU velocity blending, and
 * base odometry process-noise construction.
 */
final class SlipMath {
  private static final double kMaxSingleStepAccelResidualMps2 = 25.0;
  private static final double kKinematicExcessWeight = 6.0;
  private static final double kOmegaExcessWeight = 3.0;

  /** Utility class; not instantiable. */
  private SlipMath() {}

  /**
   * Computes robot-frame forward acceleration implied by wheel velocity changes including the
   * centripetal {@code -omega * vy} term, in m/s^2.
   *
   * @param wheelVx current wheel-implied forward velocity, in m/s
   * @param prevWheelVx previous wheel-implied forward velocity, in m/s
   * @param wheelVy current wheel-implied leftward velocity, in m/s
   * @param omega measured yaw angular velocity, in rad/s
   * @param dt elapsed step duration, in seconds
   * @return wheel-implied forward linear acceleration, in m/s^2
   */
  static double wheelImpliedAccelX(
      double wheelVx, double prevWheelVx, double wheelVy, double omega, double dt) {
    return (wheelVx - prevWheelVx) / dt - omega * wheelVy;
  }

  /**
   * Computes robot-frame leftward acceleration implied by wheel velocity changes including the
   * centripetal {@code +omega * vx} term, in m/s^2.
   *
   * @param wheelVy current wheel-implied leftward velocity, in m/s
   * @param prevWheelVy previous wheel-implied leftward velocity, in m/s
   * @param wheelVx current wheel-implied forward velocity, in m/s
   * @param omega measured yaw angular velocity, in rad/s
   * @param dt elapsed step duration, in seconds
   * @return wheel-implied leftward linear acceleration, in m/s^2
   */
  static double wheelImpliedAccelY(
      double wheelVy, double prevWheelVy, double wheelVx, double omega, double dt) {
    return (wheelVy - prevWheelVy) / dt + omega * wheelVx;
  }

  /**
   * Clamps a single-step IMU-minus-wheel acceleration residual to bound asynchronous CAN
   * quantization spikes symmetrically.
   *
   * @param imuAccelMps2 measured robot-frame IMU acceleration, in m/s^2
   * @param wheelAccelMps2 wheel-implied robot-frame acceleration, in m/s^2
   * @return clamped residual in {@code [-25, 25]} m/s^2
   */
  static double clampedAccelResidual(double imuAccelMps2, double wheelAccelMps2) {
    return MathUtil.clamp(
        imuAccelMps2 - wheelAccelMps2,
        -kMaxSingleStepAccelResidualMps2,
        kMaxSingleStepAccelResidualMps2);
  }

  /**
   * Applies exponential low-pass smoothing {@code alpha * prev + (1 - alpha) * sample}.
   *
   * @param prev previous filtered value
   * @param sample new raw sample
   * @param alpha retention factor in {@code [0, 1]}
   * @return updated filtered value
   */
  static double lowPass(double prev, double sample, double alpha) {
    return alpha * prev + (1.0 - alpha) * sample;
  }

  /**
   * Scales a 20 ms nominal IIR retention factor to an arbitrary step duration {@code dtSeconds},
   * preserving the exact physical time constant across 50 Hz and 200/250 Hz sampling rates.
   *
   * @param smoothingAt20Ms retention factor tuned for a 0.02 s period, in {@code [0, 0.99]}
   * @param dtSeconds actual elapsed step duration, in seconds
   * @return equivalent retention factor for {@code dtSeconds}
   */
  static double dtScaledSmoothing(double smoothingAt20Ms, double dtSeconds) {
    if (Math.abs(dtSeconds - 0.02) < 1e-9) {
      return smoothingAt20Ms;
    }
    double clamped = MathUtil.clamp(smoothingAt20Ms, 0.0, 0.99);
    return Math.pow(clamped, Math.max(dtSeconds, 1e-4) / 0.02);
  }

  /**
   * Scales per-step 1-sigma base odometry noise by {@code sqrt(dt / 0.02)} so variance accumulation
   * per unit time is invariant to sub-stepping rate.
   *
   * @param dtSeconds actual elapsed step duration, in seconds
   * @return 1-sigma base-noise multiplier (exact {@code 1.0} at 0.02 s)
   */
  static double dtNoiseScale(double dtSeconds) {
    if (Math.abs(dtSeconds - 0.02) < 1e-9) {
      return 1.0;
    }
    return Math.sqrt(Math.max(dtSeconds, 1e-4) / 0.02);
  }

  /**
   * Returns Euclidean vector magnitude {@code sqrt(x^2 + y^2)}.
   *
   * @param x first component
   * @param y second component
   * @return vector norm in the same units as inputs
   */
  static double vectorNorm(double x, double y) {
    return Math.hypot(x, y);
  }

  /**
   * Converts a non-negative variance into a 1-sigma standard deviation.
   *
   * @param variance variance value (clamped to {@code >= 0})
   * @return standard deviation in square-root units of {@code variance}
   */
  static double stdDevFromVariance(double variance) {
    return Math.sqrt(Math.max(0.0, variance));
  }

  /**
   * Computes the wheel velocity blending weight during detected slip, falling smoothly from {@code
   * maxTrust} toward {@code minTrust} as residual magnitude exceeds {@code threshold}.
   *
   * @param slipMagnitude filtered IMU residual magnitude, in m/s^2
   * @param threshold activation threshold, in m/s^2
   * @param falloff hyperbolic decay slope
   * @param minTrustConfig configured lower trust bound in {@code [0, 1]}
   * @param maxTrustConfig configured upper trust bound in {@code [0, 1]}
   * @return clamped wheel velocity weight in {@code [min, max]}
   */
  static double computeWheelBlendTrust(
      double slipMagnitude,
      double threshold,
      double falloff,
      double minTrustConfig,
      double maxTrustConfig) {
    double minTrust = Math.min(minTrustConfig, maxTrustConfig);
    double maxTrust = Math.max(minTrustConfig, maxTrustConfig);
    double rawTrust = 1.0 / (1.0 + falloff * (slipMagnitude - threshold));
    return MathUtil.clamp(rawTrust, minTrust, maxTrust);
  }

  /**
   * Predicts next robot-frame forward velocity by integrating IMU acceleration over {@code dt}.
   *
   * @param prevVx previous blended forward velocity, in m/s
   * @param prevVy previous blended leftward velocity, in m/s
   * @param imuAx robot-frame forward IMU acceleration, in m/s^2
   * @param omega measured yaw rate, in rad/s
   * @param dt elapsed step duration, in seconds
   * @return IMU-predicted forward velocity, in m/s
   */
  static double predictImuVx(double prevVx, double prevVy, double imuAx, double omega, double dt) {
    return prevVx + (imuAx + omega * prevVy) * dt;
  }

  /**
   * Predicts next robot-frame leftward velocity by integrating IMU acceleration over {@code dt}.
   *
   * @param prevVx previous blended forward velocity, in m/s
   * @param prevVy previous blended leftward velocity, in m/s
   * @param imuAy robot-frame leftward IMU acceleration, in m/s^2
   * @param omega measured yaw rate, in rad/s
   * @param dt elapsed step duration, in seconds
   * @return IMU-predicted leftward velocity, in m/s
   */
  static double predictImuVy(double prevVx, double prevVy, double imuAy, double omega, double dt) {
    return prevVy + (imuAy - omega * prevVx) * dt;
  }

  /**
   * Combines IMU, kinematic-wheel, and gyro-omega excess slip indicators into a single non-negative
   * excess score used to scale process-noise inflation.
   *
   * @param imuExcess IMU acceleration excess above threshold, in m/s^2
   * @param filtKinematicSlipMps filtered 4-wheel kinematic residual, in m/s
   * @param kinematicThresholdMps kinematic slip activation threshold, in m/s
   * @param filtOmegaSlipRadPerSec filtered wheel-vs-gyro omega residual, in rad/s
   * @param omegaThresholdRadPerSec omega slip activation threshold, in rad/s
   * @return combined slip excess ({@code 0.0} when no channel exceeds its threshold)
   */
  static double computeCombinedSlipExcess(
      double imuExcess,
      double filtKinematicSlipMps,
      double kinematicThresholdMps,
      double filtOmegaSlipRadPerSec,
      double omegaThresholdRadPerSec) {
    double kinExcess =
        Math.max(0.0, filtKinematicSlipMps - kinematicThresholdMps) * kKinematicExcessWeight;
    double omegaExcess =
        Math.max(0.0, filtOmegaSlipRadPerSec - omegaThresholdRadPerSec) * kOmegaExcessWeight;
    return Math.max(imuExcess, Math.max(kinExcess, omegaExcess));
  }

  /**
   * Populates the diagonal base odometry process-noise covariance matrix {@code outQBody}.
   *
   * @param fusedDx fused body-frame forward displacement, in meters
   * @param fusedDy fused body-frame leftward displacement, in meters
   * @param dtheta gyro yaw increment, in radians
   * @param basePosNoiseMeters base position std-dev per step, in meters
   * @param distNoiseFraction extra position std-dev per meter driven
   * @param baseHeadingNoiseRadians base heading std-dev per step, in radians
   * @param turnNoiseFraction extra heading std-dev per radian turned
   * @param outQBody 9-element row-major 3x3 covariance matrix overwritten in place
   */
  static void fillBaseOdometryNoise(
      double fusedDx,
      double fusedDy,
      double dtheta,
      double basePosNoiseMeters,
      double distNoiseFraction,
      double baseHeadingNoiseRadians,
      double turnNoiseFraction,
      double[] outQBody) {
    double distStep = Math.hypot(fusedDx, fusedDy);
    double posSigma = basePosNoiseMeters + distNoiseFraction * distStep;
    double rotSigma = baseHeadingNoiseRadians + turnNoiseFraction * Math.abs(dtheta);
    Mat3.setZero(outQBody);
    outQBody[0] = posSigma * posSigma;
    outQBody[4] = posSigma * posSigma;
    outQBody[8] = rotSigma * rotSigma;
  }
}
