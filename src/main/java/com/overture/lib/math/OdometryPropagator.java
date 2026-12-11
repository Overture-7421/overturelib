// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

/**
 * Package-private SE(2) odometry and covariance propagator owned by {@link SlipAwarePoseEstimator}.
 */
final class OdometryPropagator {
  private final double[] scratchDeltaXy = new double[2];
  private final double[] scratchPose = new double[3];

  /** Constructs a propagator with preallocated scratch storage. */
  OdometryPropagator() {}

  /**
   * Propagates {@code (x, y, theta, covIn)} across body twist {@code (dx, dy, dtheta)} with body
   * process noise {@code qBody}, writing the next pose into {@code outPose} and next covariance
   * into {@code outCov}.
   *
   * @param x initial field X, in meters
   * @param y initial field Y, in meters
   * @param theta initial field heading, in radians
   * @param covIn 3x3 input covariance matrix
   * @param dx body-frame forward displacement, in meters
   * @param dy body-frame leftward displacement, in meters
   * @param dtheta yaw increment, in radians
   * @param qBody 3x3 body-frame process noise covariance
   * @param outPose 3-element output receiving {@code [nextX, nextY, nextThetaRad]}
   * @param outCov 3x3 output covariance matrix
   */
  void propagate(
      double x,
      double y,
      double theta,
      double[] covIn,
      double dx,
      double dy,
      double dtheta,
      double[] qBody,
      double[] outPose,
      double[] outCov) {
    PoseFilterMath.propagateBodyTwistAndCovariance(
        x, y, theta, covIn, dx, dy, dtheta, qBody, scratchDeltaXy, outPose, outCov);
  }

  /**
   * Propagates {@code prev} into {@code cur} using the twist and body noise stored on {@code cur}.
   *
   * @param prev preceding historical snapshot
   * @param cur snapshot overwritten with propagated pose and covariance
   */
  void propagateSnapshot(PoseHistory.Snapshot prev, PoseHistory.Snapshot cur) {
    propagate(
        prev.x,
        prev.y,
        prev.thetaRad,
        prev.P,
        cur.twistDx,
        cur.twistDy,
        cur.twistDtheta,
        cur.QBody,
        scratchPose,
        cur.P);
    cur.x = scratchPose[0];
    cur.y = scratchPose[1];
    cur.thetaRad = scratchPose[2];
  }
}
