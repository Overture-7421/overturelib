// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import java.util.Arrays;

/**
 * Allocation-free 3x3 row-major matrix operations used by {@link SlipAwarePoseEstimator}.
 *
 * <p>Every matrix is a {@code double[9]} laid out row by row: {@code m[3 * r + c]}. Keeping the
 * filter's covariance math in primitive arrays avoids allocating EJML wrappers during high-rate
 * odometry updates and out-of-order vision replays.
 */
final class Mat3 {
  private static final double kMinVariance = 1e-9;
  private static final double kSingularDeterminantThreshold = 1e-18;

  private Mat3() {}

  /** Fills all 9 entries of {@code m} with {@code 0.0}. */
  static void setZero(double[] m) {
    Arrays.fill(m, 0.0);
  }

  /** Sets {@code m} to the 3x3 identity matrix. */
  static void setIdentity(double[] m) {
    setZero(m);
    m[0] = 1.0;
    m[4] = 1.0;
    m[8] = 1.0;
  }

  /** Copies all 9 entries of {@code src} into {@code dst}. */
  static void copy(double[] src, double[] dst) {
    System.arraycopy(src, 0, dst, 0, 9);
  }

  /** Computes {@code out = a + b} element-wise. */
  static void add(double[] a, double[] b, double[] out) {
    for (int i = 0; i < 9; i++) {
      out[i] = a[i] + b[i];
    }
  }

  /** Computes {@code out = s * a} element-wise. */
  static void scale(double[] a, double s, double[] out) {
    for (int i = 0; i < 9; i++) {
      out[i] = a[i] * s;
    }
  }

  /** Computes {@code out = a * b}. {@code out} must not alias {@code a} or {@code b}. */
  static void mult(double[] a, double[] b, double[] out) {
    out[0] = a[0] * b[0] + a[1] * b[3] + a[2] * b[6];
    out[1] = a[0] * b[1] + a[1] * b[4] + a[2] * b[7];
    out[2] = a[0] * b[2] + a[1] * b[5] + a[2] * b[8];

    out[3] = a[3] * b[0] + a[4] * b[3] + a[5] * b[6];
    out[4] = a[3] * b[1] + a[4] * b[4] + a[5] * b[7];
    out[5] = a[3] * b[2] + a[4] * b[5] + a[5] * b[8];

    out[6] = a[6] * b[0] + a[7] * b[3] + a[8] * b[6];
    out[7] = a[6] * b[1] + a[7] * b[4] + a[8] * b[7];
    out[8] = a[6] * b[2] + a[7] * b[5] + a[8] * b[8];
  }

  /** Computes {@code out = a * b^T}. {@code out} must not alias {@code a} or {@code b}. */
  static void multTransposeB(double[] a, double[] b, double[] out) {
    out[0] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    out[1] = a[0] * b[3] + a[1] * b[4] + a[2] * b[5];
    out[2] = a[0] * b[6] + a[1] * b[7] + a[2] * b[8];

    out[3] = a[3] * b[0] + a[4] * b[1] + a[5] * b[2];
    out[4] = a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
    out[5] = a[3] * b[6] + a[4] * b[7] + a[5] * b[8];

    out[6] = a[6] * b[0] + a[7] * b[1] + a[8] * b[2];
    out[7] = a[6] * b[3] + a[7] * b[4] + a[8] * b[5];
    out[8] = a[6] * b[6] + a[7] * b[7] + a[8] * b[8];
  }

  /**
   * Propagates the 3x3 pose covariance across one SE(2) step: {@code outP = F * P * F^T + R * QBody
   * * R^T}, where {@code F = [[1, 0, -dYw], [0, 1, +dXw], [0, 0, 1]]} and {@code R} rotates from
   * body frame to field frame by {@code (cosTheta, sinTheta)}. {@code outP} may alias {@code P}.
   */
  static void propagateCovariance(
      double[] P,
      double dXw,
      double dYw,
      double cosTheta,
      double sinTheta,
      double[] QBody,
      double[] outP) {
    double p00 = P[0];
    double p01 = P[1];
    double p02 = P[2];
    double p10 = P[3];
    double p11 = P[4];
    double p12 = P[5];
    double p20 = P[6];
    double p21 = P[7];
    double p22 = P[8];

    // F * P
    double fp00 = p00 - dYw * p20;
    double fp01 = p01 - dYw * p21;
    double fp02 = p02 - dYw * p22;
    double fp10 = p10 + dXw * p20;
    double fp11 = p11 + dXw * p21;
    double fp12 = p12 + dXw * p22;

    // (F * P) * F^T
    double fpf00 = fp00 - dYw * fp02;
    double fpf01 = fp01 + dXw * fp02;
    double fpf02 = fp02;
    double fpf10 = fp10 - dYw * fp12;
    double fpf11 = fp11 + dXw * fp12;
    double fpf12 = fp12;
    double fpf20 = p20 - dYw * p22;
    double fpf21 = p21 + dXw * p22;
    double fpf22 = p22;

    // R * QBody * R^T (R rotates upper-left 2x2 block; row/col 2 is identity)
    double q00 = QBody[0];
    double q01 = QBody[1];
    double q02 = QBody[2];
    double q10 = QBody[3];
    double q11 = QBody[4];
    double q12 = QBody[5];
    double q20 = QBody[6];
    double q21 = QBody[7];
    double q22 = QBody[8];

    double rq00 = cosTheta * q00 - sinTheta * q10;
    double rq01 = cosTheta * q01 - sinTheta * q11;
    double rq02 = cosTheta * q02 - sinTheta * q12;
    double rq10 = sinTheta * q00 + cosTheta * q10;
    double rq11 = sinTheta * q01 + cosTheta * q11;
    double rq12 = sinTheta * q02 + cosTheta * q12;

    double rqr00 = rq00 * cosTheta - rq01 * sinTheta;
    double rqr01 = rq00 * sinTheta + rq01 * cosTheta;
    double rqr02 = rq02;
    double rqr10 = rq10 * cosTheta - rq11 * sinTheta;
    double rqr11 = rq10 * sinTheta + rq11 * cosTheta;
    double rqr12 = rq12;
    double rqr20 = q20 * cosTheta - q21 * sinTheta;
    double rqr21 = q20 * sinTheta + q21 * cosTheta;
    double rqr22 = q22;

    outP[0] = Math.max(fpf00 + rqr00, kMinVariance);
    outP[4] = Math.max(fpf11 + rqr11, kMinVariance);
    outP[8] = Math.max(fpf22 + rqr22, kMinVariance);

    double s01 = 0.5 * ((fpf01 + rqr01) + (fpf10 + rqr10));
    double s02 = 0.5 * ((fpf02 + rqr02) + (fpf20 + rqr20));
    double s12 = 0.5 * ((fpf12 + rqr12) + (fpf21 + rqr21));
    outP[1] = s01;
    outP[3] = s01;
    outP[2] = s02;
    outP[6] = s02;
    outP[5] = s12;
    outP[7] = s12;
  }

  /**
   * Analytically inverts a 3x3 matrix. Returns {@code false} when {@code a} is singular or
   * non-finite. {@code invOut} must not alias {@code a}.
   */
  static boolean invert(double[] a, double[] invOut) {
    double c00 = a[4] * a[8] - a[5] * a[7];
    double c01 = -(a[3] * a[8] - a[5] * a[6]);
    double c02 = a[3] * a[7] - a[4] * a[6];

    double det = a[0] * c00 + a[1] * c01 + a[2] * c02;
    if (!Double.isFinite(det) || Math.abs(det) < kSingularDeterminantThreshold) {
      return false;
    }

    double invDet = 1.0 / det;

    double c10 = -(a[1] * a[8] - a[2] * a[7]);
    double c11 = a[0] * a[8] - a[2] * a[6];
    double c12 = -(a[0] * a[7] - a[1] * a[6]);

    double c20 = a[1] * a[5] - a[2] * a[4];
    double c21 = -(a[0] * a[5] - a[2] * a[3]);
    double c22 = a[0] * a[4] - a[1] * a[3];

    invOut[0] = c00 * invDet;
    invOut[1] = c10 * invDet;
    invOut[2] = c20 * invDet;
    invOut[3] = c01 * invDet;
    invOut[4] = c11 * invDet;
    invOut[5] = c21 * invDet;
    invOut[6] = c02 * invDet;
    invOut[7] = c12 * invDet;
    invOut[8] = c22 * invDet;
    return true;
  }

  /**
   * Joseph-form covariance update for {@code H = I}: {@code outP = (I - K) * P * (I - K)^T + K * R
   * * K^T}, symmetrized with positive diagonal floors. {@code outP} may alias {@code P}.
   */
  static void josephUpdateIdentityH(
      double[] P,
      double[] K,
      double[] R,
      double[] scratch1,
      double[] scratch2,
      double[] scratch3,
      double[] outP) {
    // scratch1 = I - K
    for (int i = 0; i < 9; i++) {
      scratch1[i] = -K[i];
    }
    scratch1[0] += 1.0;
    scratch1[4] += 1.0;
    scratch1[8] += 1.0;

    // scratch2 = (I - K) * P
    mult(scratch1, P, scratch2);
    // scratch3 = (I - K) * P * (I - K)^T
    multTransposeB(scratch2, scratch1, scratch3);

    // scratch1 = K * R
    mult(K, R, scratch1);
    // scratch2 = K * R * K^T
    multTransposeB(scratch1, K, scratch2);

    outP[0] = Math.max(scratch3[0] + scratch2[0], kMinVariance);
    outP[4] = Math.max(scratch3[4] + scratch2[4], kMinVariance);
    outP[8] = Math.max(scratch3[8] + scratch2[8], kMinVariance);

    double s01 = 0.5 * ((scratch3[1] + scratch2[1]) + (scratch3[3] + scratch2[3]));
    double s02 = 0.5 * ((scratch3[2] + scratch2[2]) + (scratch3[6] + scratch2[6]));
    double s12 = 0.5 * ((scratch3[5] + scratch2[5]) + (scratch3[7] + scratch2[7]));
    outP[1] = s01;
    outP[3] = s01;
    outP[2] = s02;
    outP[6] = s02;
    outP[5] = s12;
    outP[7] = s12;
  }
}
