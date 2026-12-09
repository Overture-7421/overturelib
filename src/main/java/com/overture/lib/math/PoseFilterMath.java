// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

/**
 * Package-private pure math primitives for {@link SlipAwarePoseEstimator}.
 *
 * <p>Isolates SE(2) twist integration, 3x3 EKF matrix algebra, directional line-of-sight vision
 * covariance construction, Mahalanobis distance, Joseph-form Kalman updates, and camera-bias EKF
 * updates so {@link SlipAwarePoseEstimator} reads as high-level localization policy without inline
 * matrix index arithmetic.
 */
final class PoseFilterMath {
  private static final double kCameraBiasMinVariance = 1e-5;

  /** Utility class; not instantiable. */
  private PoseFilterMath() {}

  /**
   * Computes the RMS encoder-only rigid-body velocity disagreement across swerve corners (m/s),
   * catching 1-3 spinning or airborne wheels even without an IMU.
   */
  static double computeKinematicWheelResidualMps(
      Translation2d[] moduleLocations,
      SwerveModulePosition[] prevPositions,
      SwerveModulePosition[] curPositions,
      Twist2d rawTwist,
      double dtheta,
      double safeDt) {
    double kinResSqSum = 0.0;
    int modCount =
        Math.min(moduleLocations.length, Math.min(prevPositions.length, curPositions.length));
    for (int i = 0; i < modCount; i++) {
      double dd = curPositions[i].distanceMeters - prevPositions[i].distanceMeters;
      Rotation2d ang = curPositions[i].angle;
      double mx = dd * ang.getCos();
      double my = dd * ang.getSin();
      double px = rawTwist.dx - dtheta * moduleLocations[i].getY();
      double py = rawTwist.dy + dtheta * moduleLocations[i].getX();
      double ex = mx - px;
      double ey = my - py;
      kinResSqSum += ex * ex + ey * ey;
    }
    return modCount > 0 ? Math.sqrt(kinResSqSum / modCount) / safeDt : 0.0;
  }

  /**
   * Integrates a body-frame twist {@code (dx, dy, dtheta)} from heading {@code theta} using the
   * exact SE(2) exponential map, writing world displacement {@code (dXw, dYw)} into {@code out}.
   */
  static void integrateBodyTwistToWorld(
      double dx, double dy, double dtheta, double cosTheta, double sinTheta, double[] outDeltaXy) {
    double s;
    double c;
    if (Math.abs(dtheta) < 1e-9) {
      s = 1.0 - (dtheta * dtheta) / 6.0;
      c = 0.5 * dtheta;
    } else {
      s = Math.sin(dtheta) / dtheta;
      c = (1.0 - Math.cos(dtheta)) / dtheta;
    }
    double dlx = dx * s - dy * c;
    double dly = dx * c + dy * s;
    outDeltaXy[0] = dlx * cosTheta - dly * sinTheta;
    outDeltaXy[1] = dlx * sinTheta + dly * cosTheta;
  }

  /**
   * Propagates pose {@code (x, y, theta)} and 3x3 covariance {@code covIn} across body twist {@code
   * (dx, dy, dtheta)} with body process noise {@code qBody}, writing {@code [nextX, nextY,
   * nextThetaRad]} into {@code outPose} and the updated covariance into {@code outCov}.
   */
  static void propagateBodyTwistAndCovariance(
      double x,
      double y,
      double theta,
      double[] covIn,
      double dx,
      double dy,
      double dtheta,
      double[] qBody,
      double[] scratchDeltaXy,
      double[] outPose,
      double[] outCov) {
    double cosTheta = Math.cos(theta);
    double sinTheta = Math.sin(theta);
    integrateBodyTwistToWorld(dx, dy, dtheta, cosTheta, sinTheta, scratchDeltaXy);
    outPose[0] = x + scratchDeltaXy[0];
    outPose[1] = y + scratchDeltaXy[1];
    outPose[2] = MathUtil.angleModulus(theta + dtheta);
    Mat3.propagateCovariance(
        covIn, scratchDeltaXy[0], scratchDeltaXy[1], cosTheta, sinTheta, qBody, outCov);
  }

  /**
   * Adds directional (along-slip) and isotropic slip process noise into the 3x3 body-frame process
   * covariance {@code stepQBody}.
   */
  static void addSlipProcessNoise(
      double[] stepQBody,
      double filtNuAx,
      double filtNuAy,
      double safeDt,
      double slipAlongGain,
      double imuExcess,
      double isoSigma,
      double rotExcessSigma) {
    double isoVar = isoSigma * isoSigma;
    if (imuExcess > 0.0) {
      double scale = safeDt * slipAlongGain;
      double sx = filtNuAx * scale;
      double sy = filtNuAy * scale;
      stepQBody[0] += 4.0 * sx * sx;
      stepQBody[1] += 4.0 * sx * sy;
      stepQBody[3] += 4.0 * sy * sx;
      stepQBody[4] += 4.0 * sy * sy;
    }
    stepQBody[0] += isoVar;
    stepQBody[4] += isoVar;
    stepQBody[8] += rotExcessSigma * rotExcessSigma;
  }

  /**
   * Computes the unit line-of-sight vector {@code (urx, ury)} from the visible tag centroid toward
   * the camera, returning the geometric distance (meters) and writing {@code (urx, ury)} into
   * {@code outUnitRay}.
   */
  static double computeLineOfSight(
      double camFieldX,
      double camFieldY,
      Translation2d tagCentroidField,
      double fallbackDistMeters,
      double robotHeadingRad,
      double cameraYawRad,
      double[] outUnitRay) {
    if (tagCentroidField != null) {
      double rx = camFieldX - tagCentroidField.getX();
      double ry = camFieldY - tagCentroidField.getY();
      double geometricDist = Math.hypot(rx, ry);
      if (geometricDist > 1e-3) {
        outUnitRay[0] = rx / geometricDist;
        outUnitRay[1] = ry / geometricDist;
        return geometricDist;
      }
      double rayHeading = robotHeadingRad + cameraYawRad;
      outUnitRay[0] = -Math.cos(rayHeading);
      outUnitRay[1] = -Math.sin(rayHeading);
      return geometricDist;
    }
    double rayHeading = robotHeadingRad + cameraYawRad;
    outUnitRay[0] = -Math.cos(rayHeading);
    outUnitRay[1] = -Math.sin(rayHeading);
    return fallbackDistMeters;
  }

  /**
   * Rotates directional range/cross-range vision variances into the field frame and adds camera
   * bias uncertainty {@code H_bias * P_bias * H_bias^T} when camera offsets are enabled.
   */
  static void buildVisionMeasurementCovariance(
      double urx,
      double ury,
      double varRange,
      double varCross,
      double sigmaTheta,
      double hb00,
      double hb01,
      double hb02,
      double hb10,
      double hb11,
      double hb12,
      double[] biasCovP,
      boolean applyCameraOffsets,
      double[] outR) {
    double ucx = -ury;
    double ucy = urx;

    double hbp00 = 0.0;
    double hbp01 = 0.0;
    double hbp11 = 0.0;
    if (applyCameraOffsets) {
      double t00 = hb00 * biasCovP[0] + hb01 * biasCovP[3] + hb02 * biasCovP[6];
      double t01 = hb00 * biasCovP[1] + hb01 * biasCovP[4] + hb02 * biasCovP[7];
      double t02 = hb00 * biasCovP[2] + hb01 * biasCovP[5] + hb02 * biasCovP[8];
      double t10 = hb10 * biasCovP[0] + hb11 * biasCovP[3] + hb12 * biasCovP[6];
      double t11 = hb10 * biasCovP[1] + hb11 * biasCovP[4] + hb12 * biasCovP[7];
      double t12 = hb10 * biasCovP[2] + hb11 * biasCovP[5] + hb12 * biasCovP[8];
      hbp00 = t00 * hb00 + t01 * hb01 + t02 * hb02;
      hbp01 =
          0.5 * ((t00 * hb10 + t01 * hb11 + t02 * hb12) + (t10 * hb00 + t11 * hb01 + t12 * hb02));
      hbp11 = t10 * hb10 + t11 * hb11 + t12 * hb12;
    }

    Mat3.setZero(outR);
    outR[0] = urx * urx * varRange + ucx * ucx * varCross + hbp00;
    double r01 = urx * ury * varRange + ucx * ucy * varCross + hbp01;
    outR[1] = r01;
    outR[3] = r01;
    outR[4] = ury * ury * varRange + ucy * ucy * varCross + hbp11;
    outR[8] = sigmaTheta * sigmaTheta;
  }

  /**
   * Computes innovation covariance {@code S = P + R}, its inverse {@code S^-1}, and squared
   * Mahalanobis distance {@code v^T S^-1 v}. Returns {@link Double#NaN} if {@code S} is singular.
   */
  static double computeMahalanobisSquared(
      double[] stateP,
      double[] measR,
      double innov0,
      double innov1,
      double innov2,
      double[] scratchS,
      double[] outSInv) {
    Mat3.add(stateP, measR, scratchS);
    if (!Mat3.invert(scratchS, outSInv)) {
      return Double.NaN;
    }
    double sInvInnov0 = outSInv[0] * innov0 + outSInv[1] * innov1 + outSInv[2] * innov2;
    double sInvInnov1 = outSInv[3] * innov0 + outSInv[4] * innov1 + outSInv[5] * innov2;
    double sInvInnov2 = outSInv[6] * innov0 + outSInv[7] * innov1 + outSInv[8] * innov2;
    return innov0 * sInvInnov0 + innov1 * sInvInnov1 + innov2 * sInvInnov2;
  }

  /**
   * Applies the Kalman gain {@code K = P * S^-1} to compute the state correction {@code (dx, dy,
   * dtheta)} into {@code outDeltaPose} and updates {@code stateP} in place via the Joseph form.
   */
  static void applyKalmanPoseUpdate(
      double[] stateP,
      double[] measSInv,
      double[] measREff,
      double innov0,
      double innov1,
      double innov2,
      double[] scratchK,
      double[] scratch1,
      double[] scratch2,
      double[] scratch3,
      double[] outDeltaPose) {
    Mat3.mult(stateP, measSInv, scratchK);
    outDeltaPose[0] = scratchK[0] * innov0 + scratchK[1] * innov1 + scratchK[2] * innov2;
    outDeltaPose[1] = scratchK[3] * innov0 + scratchK[4] * innov1 + scratchK[5] * innov2;
    outDeltaPose[2] = scratchK[6] * innov0 + scratchK[7] * innov1 + scratchK[8] * innov2;
    Mat3.josephUpdateIdentityH(stateP, scratchK, measREff, scratch1, scratch2, scratch3, stateP);
  }

  /** Reusable 3x3 scratch matrices for allocation-free camera-bias EKF updates. */
  static final class BiasScratch {
    final double[] h3 = new double[9];
    final double[] rb = new double[9];
    final double[] sb = new double[9];
    final double[] sbInv = new double[9];
    final double[] kb = new double[9];
    final double[] s1 = new double[9];
    final double[] s2 = new double[9];
    final double[] s3 = new double[9];

    /** Constructs preallocated scratch matrices for {@link #updateCameraBiasState}. */
    BiasScratch() {}
  }

  /**
   * Executes one damped EKF update on a camera's learned 3-state mounting bias {@code [bx, by,
   * byaw]} and its 3x3 covariance {@code biasP}, clamping offsets and keeping a minimum variance
   * floor so a bracket bumped mid-match can keep adapting.
   */
  static void updateCameraBiasState(
      double[] biasState,
      double[] biasP,
      double[] rawResidual,
      boolean hasClean3dHeading,
      double[] hb,
      double[] measR,
      double[] snapP,
      double learningGain,
      double maxOffsetMeters,
      double maxYawOffsetRadians,
      BiasScratch buf) {
    populateBiasJacobian(buf.h3, hb, hasClean3dHeading);
    if (!computeBiasGain(biasP, measR, snapP, hasClean3dHeading, buf)) {
      return;
    }
    applyDampedBiasStateStep(
        biasState, rawResidual, buf.h3, buf.kb, learningGain, maxOffsetMeters, maxYawOffsetRadians);
    updateBiasCovariance(biasP, buf.h3, buf.kb, learningGain, buf.s1, buf.s2, buf.s3);
  }

  /** Populates the 3x3 camera-bias observation Jacobian {@code biasH3}. */
  private static void populateBiasJacobian(
      double[] biasH3, double[] hb, boolean hasClean3dHeading) {
    Mat3.setZero(biasH3);
    biasH3[0] = hb[0];
    biasH3[1] = hb[1];
    biasH3[2] = hb[2];
    biasH3[3] = hb[3];
    biasH3[4] = hb[4];
    biasH3[5] = hb[5];
    if (hasClean3dHeading) {
      biasH3[8] = 1.0;
    }
  }

  /** Computes the camera-bias Kalman gain {@code buf.kb}; returns {@code false} if singular. */
  private static boolean computeBiasGain(
      double[] biasP, double[] measR, double[] snapP, boolean hasClean3dHeading, BiasScratch buf) {
    Mat3.add(measR, snapP, buf.rb);
    if (!hasClean3dHeading) {
      buf.rb[8] = 1e6;
    }
    Mat3.mult(buf.h3, biasP, buf.s1);
    Mat3.multTransposeB(buf.s1, buf.h3, buf.s2);
    Mat3.add(buf.s2, buf.rb, buf.sb);
    if (!Mat3.invert(buf.sb, buf.sbInv)) {
      return false;
    }
    Mat3.multTransposeB(biasP, buf.h3, buf.s1);
    Mat3.mult(buf.s1, buf.sbInv, buf.kb);
    return true;
  }

  /** Applies the damped Kalman innovation step to {@code biasState} with symmetric clamps. */
  private static void applyDampedBiasStateStep(
      double[] biasState,
      double[] rawRes,
      double[] biasH3,
      double[] biasKB,
      double learningGain,
      double maxOffsetMeters,
      double maxYawOffsetRadians) {
    double bx = biasState[0];
    double by = biasState[1];
    double byaw = biasState[2];
    double i0 = rawRes[0] - (biasH3[0] * bx + biasH3[1] * by + biasH3[2] * byaw);
    double i1 = rawRes[1] - (biasH3[3] * bx + biasH3[4] * by + biasH3[5] * byaw);
    double i2 = rawRes[2] - (biasH3[6] * bx + biasH3[7] * by + biasH3[8] * byaw);
    double dbx = learningGain * (biasKB[0] * i0 + biasKB[1] * i1 + biasKB[2] * i2);
    double dby = learningGain * (biasKB[3] * i0 + biasKB[4] * i1 + biasKB[5] * i2);
    double dbyaw = learningGain * (biasKB[6] * i0 + biasKB[7] * i1 + biasKB[8] * i2);
    biasState[0] = MathUtil.clamp(bx + dbx, -maxOffsetMeters, maxOffsetMeters);
    biasState[1] = MathUtil.clamp(by + dby, -maxOffsetMeters, maxOffsetMeters);
    biasState[2] =
        MathUtil.clamp(
            MathUtil.angleModulus(byaw + dbyaw), -maxYawOffsetRadians, maxYawOffsetRadians);
  }

  /** Updates {@code biasP = (I - gain * K * H) * P} with variance floor and symmetrization. */
  private static void updateBiasCovariance(
      double[] biasP,
      double[] biasH3,
      double[] biasKB,
      double learningGain,
      double[] scratch1,
      double[] scratch2,
      double[] scratch3) {
    Mat3.mult(biasKB, biasH3, scratch1);
    for (int i = 0; i < 9; i++) {
      scratch2[i] = -learningGain * scratch1[i];
    }
    scratch2[0] += 1.0;
    scratch2[4] += 1.0;
    scratch2[8] += 1.0;
    Mat3.mult(scratch2, biasP, scratch3);
    biasP[0] = Math.max(scratch3[0], kCameraBiasMinVariance);
    biasP[4] = Math.max(scratch3[4], kCameraBiasMinVariance);
    biasP[8] = Math.max(scratch3[8], kCameraBiasMinVariance);
    double p01 = 0.5 * (scratch3[1] + scratch3[3]);
    double p02 = 0.5 * (scratch3[2] + scratch3[6]);
    double p12 = 0.5 * (scratch3[5] + scratch3[7]);
    biasP[1] = p01;
    biasP[3] = p01;
    biasP[2] = p02;
    biasP[6] = p02;
    biasP[5] = p12;
    biasP[7] = p12;
  }
}
