// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;

/**
 * Package-private pure math helpers for AprilTag vision geometry, distance/ambiguity noise shaping,
 * and outlier gate thresholds.
 */
final class VisionGateMath {
  private static final double kUntrustedHeadingStdDevRadians = 30.0;

  /** Utility class; not instantiable. */
  private VisionGateMath() {}

  /**
   * Computes {@code (cos(theta), sin(theta))} and the camera's field-frame position {@code
   * (camFieldX, camFieldY)}, writing {@code [cosTheta, sinTheta, camFieldX, camFieldY]} into {@code
   * out}.
   *
   * @param robotX robot field X, in meters
   * @param robotY robot field Y, in meters
   * @param robotThetaRad robot field heading, in radians
   * @param camRelX camera forward offset in robot frame, in meters
   * @param camRelY camera leftward offset in robot frame, in meters
   * @param out 4-element buffer receiving {@code [cosTheta, sinTheta, camFieldX, camFieldY]}
   */
  static void computeCameraFieldPose(
      double robotX,
      double robotY,
      double robotThetaRad,
      double camRelX,
      double camRelY,
      double[] out) {
    double cosTheta = Math.cos(robotThetaRad);
    double sinTheta = Math.sin(robotThetaRad);
    out[0] = cosTheta;
    out[1] = sinTheta;
    out[2] = robotX + cosTheta * camRelX - sinTheta * camRelY;
    out[3] = robotY + sinTheta * camRelX + cosTheta * camRelY;
  }

  /**
   * Computes range, cross-range, and heading 1-sigma measurement standard deviations for a vision
   * observation, writing {@code [sigmaRangeM, sigmaCrossM, sigmaThetaRad]} into {@code outSigmas}.
   *
   * @param distMeters effective camera-to-tag distance, in meters
   * @param numTags number of visible tags
   * @param ambiguity PnP ambiguity in {@code [0, 1]}
   * @param combinedTrust combined global and per-camera trust multiplier
   * @param omegaRadPerSec robot yaw angular rate at observation time, in rad/s
   * @param yawLatencySec gyro yaw staleness for gyro-constrained solves, in seconds
   * @param hasClean3dHeading {@code true} when vision heading is independently trusted
   * @param rangeBase base range noise, in meters
   * @param rangePerM2 range noise per squared meter
   * @param crossBase base cross-range noise, in meters
   * @param crossPerM2 cross-range noise per squared meter
   * @param headingBase base heading noise, in radians
   * @param headingPerM2 heading noise per squared meter
   * @param outSigmas 3-element output receiving {@code [sigmaRange, sigmaCross, sigmaTheta]}
   */
  static void computeVisionSigmas(
      double distMeters,
      int numTags,
      double ambiguity,
      double combinedTrust,
      double omegaRadPerSec,
      double yawLatencySec,
      boolean hasClean3dHeading,
      double rangeBase,
      double rangePerM2,
      double crossBase,
      double crossPerM2,
      double headingBase,
      double headingPerM2,
      double[] outSigmas) {
    double tagFactor = 1.0 / Math.sqrt(Math.max(1, numTags));
    double ambiguityFactor = 1.0 + 2.0 * MathUtil.clamp(ambiguity, 0.0, 1.0);
    double invTrust = 1.0 / MathUtil.clamp(combinedTrust, 0.05, 20.0);
    double scale = tagFactor * ambiguityFactor * invTrust;
    double distSq = distMeters * distMeters;

    double sigmaRange = (rangeBase + rangePerM2 * distSq) * scale;
    double baseCross = (crossBase + crossPerM2 * distSq) * scale;
    double mt2SpinCrossErr = distMeters * Math.abs(omegaRadPerSec) * yawLatencySec;
    double sigmaCross = Math.hypot(baseCross, mt2SpinCrossErr);
    double sigmaTheta =
        hasClean3dHeading
            ? (headingBase + headingPerM2 * distSq) * scale
            : kUntrustedHeadingStdDevRadians;

    outSigmas[0] = sigmaRange;
    outSigmas[1] = sigmaCross;
    outSigmas[2] = sigmaTheta;
  }

  /**
   * Computes Euclidean innovation distance {@code sqrt(dx^2 + dy^2)}, in meters.
   *
   * @param dx X innovation, in meters
   * @param dy Y innovation, in meters
   * @return Euclidean distance, in meters
   */
  static double innovationNormMeters(double dx, double dy) {
    return Math.hypot(dx, dy);
  }

  /**
   * Computes the dynamic Euclidean position gate threshold from current planar position variance.
   *
   * @param pxx X position variance, in m^2
   * @param pyy Y position variance, in m^2
   * @param minGateMeters minimum gate floor, in meters
   * @param sigmas standard-deviation multiplier
   * @param marginMeters additive gate margin, in meters
   * @return Euclidean gate radius, in meters
   */
  static double computePositionGateMeters(
      double pxx, double pyy, double minGateMeters, double sigmas, double marginMeters) {
    double posUncertStd = Math.sqrt(Math.max(0.0, pxx + pyy));
    return Math.max(minGateMeters, sigmas * posUncertStd + marginMeters);
  }

  /**
   * Computes Huber-like measurement covariance scale factor when {@code mahaSq} exceeds the soft
   * threshold.
   *
   * @param mahaSq Mahalanobis squared distance
   * @param softThresholdSq soft inflation threshold
   * @param inflationSlope linear inflation slope above threshold
   * @return multiplicative scale factor ({@code >= 1.0})
   */
  static double computeSoftInflationScale(
      double mahaSq, double softThresholdSq, double inflationSlope) {
    return 1.0 + inflationSlope * (mahaSq - softThresholdSq);
  }
}
