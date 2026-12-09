// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

/**
 * Quasi-static 3D weight-transfer model for a 4-wheel swerve chassis.
 *
 * <p>Solves the minimum-norm vertical load distribution across the four contact patches:
 *
 * <pre>
 *   sum(N_i)            = m * g
 *   sum(N_i * (x_i-xc)) = -m * a_x * h_cg
 *   sum(N_i * (y_i-yc)) = -m * a_y * h_cg
 * </pre>
 *
 * <p>Accelerating forward (+a_x) shifts load onto the rear wheels; cornering left (+a_y) shifts
 * load onto the right wheels. Negative loads (wheel lift) are clamped to zero and the remaining
 * grounded wheels renormalized to support the full robot weight.
 */
public final class WeightTransferModel {
  /** Utility class; not instantiable. */
  private WeightTransferModel() {}

  /**
   * Computes the normal force (N) on each of the four wheels under static COM offset and dynamic
   * weight transfer. Used by {@link SwerveSetpointGenerator} and {@link DrivetrainDynamics} to size
   * per-wheel friction circles and anti-tip limits.
   *
   * @param profile physical drivetrain profile
   * @param com current 3D center of mass in the robot frame (+X fwd, +Y left, +Z up)
   * @param totalAxMps2 total forward horizontal acceleration including centripetal ({@code ax -
   *     omega * vy}), in m/s^2
   * @param totalAyMps2 total leftward horizontal acceleration including centripetal ({@code ay +
   *     omega * vx}), in m/s^2
   * @return per-wheel normal forces in Newtons (FL, FR, BL, BR)
   */
  public static double[] computeNormalLoads(
      ChassisProfile profile, Translation3d com, double totalAxMps2, double totalAyMps2) {
    int n = profile.moduleCount();
    double mg = profile.massKg() * ChassisProfile.kGravityMps2;
    double[] rx = new double[n];
    double[] ry = new double[n];
    double[] moments = buildSupportMoments(profile, com, rx, ry);

    double h = Math.max(0.0, com.getZ());
    double[] lambda =
        solve3x3(
            n,
            moments[0],
            moments[1],
            moments[0],
            moments[2],
            moments[3],
            moments[1],
            moments[3],
            moments[4],
            mg,
            -profile.massKg() * totalAxMps2 * h,
            -profile.massKg() * totalAyMps2 * h);
    if (lambda == null) {
      return equalLoads(n, mg);
    }
    return clampAndRenormalizeLoads(rx, ry, lambda, mg);
  }

  /** Shifts wheel coordinates into the COM frame and returns {@code [s12, s13, s22, s23, s33]}. */
  private static double[] buildSupportMoments(
      ChassisProfile profile, Translation3d com, double[] rx, double[] ry) {
    double s12 = 0.0;
    double s13 = 0.0;
    double s22 = 0.0;
    double s23 = 0.0;
    double s33 = 0.0;
    for (int i = 0; i < rx.length; i++) {
      Translation2d loc = profile.moduleLocation(i);
      rx[i] = loc.getX() - com.getX();
      ry[i] = loc.getY() - com.getY();
      s12 += rx[i];
      s13 += ry[i];
      s22 += rx[i] * rx[i];
      s23 += rx[i] * ry[i];
      s33 += ry[i] * ry[i];
    }
    return new double[] {s12, s13, s22, s23, s33};
  }

  /** Returns an array splitting total weight {@code mg} equally across {@code n} wheels. */
  private static double[] equalLoads(int n, double mg) {
    double[] loads = new double[n];
    double equal = mg / n;
    for (int i = 0; i < n; i++) {
      loads[i] = equal;
    }
    return loads;
  }

  /**
   * Evaluates {@code N_i = lambda_0 + lambda_1*rx_i + lambda_2*ry_i}, clamping lift and
   * renormalizing.
   */
  private static double[] clampAndRenormalizeLoads(
      double[] rx, double[] ry, double[] lambda, double mg) {
    int n = rx.length;
    double[] loads = new double[n];
    double sumPos = 0.0;
    boolean anyClamped = false;
    for (int i = 0; i < n; i++) {
      double load = lambda[0] + lambda[1] * rx[i] + lambda[2] * ry[i];
      if (load < 0.0) {
        loads[i] = 0.0;
        anyClamped = true;
      } else {
        loads[i] = load;
        sumPos += load;
      }
    }
    if (anyClamped && sumPos > 1e-6) {
      double scale = mg / sumPos;
      for (int i = 0; i < n; i++) {
        loads[i] *= scale;
      }
    }
    return loads;
  }

  /**
   * Returns the minimum wheel normal load divided by an equal static quarter-weight share ({@code
   * minLoad / (mg / 4)}). Used by {@link SwerveSetpointGenerator} to detect approaching wheel lift
   * and enforce anti-tip acceleration limits.
   *
   * @param normalLoads per-wheel normal forces in Newtons
   * @param massKg total robot mass in kilograms
   * @return ratio of the lightest wheel load to an equal share ({@code 0.0} indicates wheel lift)
   */
  public static double minLoadFraction(double[] normalLoads, double massKg) {
    double equalShare = (massKg * ChassisProfile.kGravityMps2) / Math.max(1, normalLoads.length);
    double minLoad = Double.POSITIVE_INFINITY;
    for (double load : normalLoads) {
      minLoad = Math.min(minLoad, load);
    }
    return equalShare > 1e-6 ? minLoad / equalShare : 1.0;
  }

  /** Solves a 3x3 linear system {@code A * x = b} by Cramer's rule, returning null if singular. */
  private static double[] solve3x3(
      double a00,
      double a01,
      double a02,
      double a10,
      double a11,
      double a12,
      double a20,
      double a21,
      double a22,
      double b0,
      double b1,
      double b2) {
    double c00 = a11 * a22 - a12 * a21;
    double c01 = a12 * a20 - a10 * a22;
    double c02 = a10 * a21 - a11 * a20;
    double det = a00 * c00 + a01 * c01 + a02 * c02;
    if (Math.abs(det) < 1e-12) {
      return null;
    }
    double invDet = 1.0 / det;
    double c10 = a02 * a21 - a01 * a22;
    double c11 = a00 * a22 - a02 * a20;
    double c12 = a01 * a20 - a00 * a21;
    double c20 = a01 * a12 - a02 * a11;
    double c21 = a02 * a10 - a00 * a12;
    double c22 = a00 * a11 - a01 * a10;

    return new double[] {
      (c00 * b0 + c10 * b1 + c20 * b2) * invDet,
      (c01 * b0 + c11 * b1 + c21 * b2) * invDet,
      (c02 * b0 + c12 * b1 + c22 * b2) * invDet
    };
  }
}
