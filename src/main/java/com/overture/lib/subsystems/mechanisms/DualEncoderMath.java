// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Pure stateless Vernier / Chinese Remainder Theorem (CRT) math for determining absolute multi-turn
 * turret position from two absolute encoders driven at different gear tooth counts (as used on v1
 * turreted Shelby and Overture Katana).
 *
 * <p>Unlike simplified difference-slope formulas that only work when {@code |N1 - N2| == gcd(N1,
 * N2)} and clip at symmetric bounds, this solver evaluates every integer revolution candidate of
 * encoder 1 across the turret's physical range {@code [minAngleDeg, maxAngleDeg]}, picks the branch
 * minimizing wrapped encoder 2 residual, fuses both encoders by inverse-variance weighting, and
 * reports residual and ambiguity margin for slipped-gear fault detection.
 */
public final class DualEncoderMath {
  private static final double kCircleDeg = 360.0;
  private static final double kHalfCircleDeg = 180.0;
  private static final double kMinSearchMarginDeg = 15.0;
  private static final double kIntegerTolerance = 1e-6;

  /**
   * Immutable result of solving a turret angle from two absolute encoder readings.
   *
   * @param angleDegrees fused absolute turret angle in degrees (or {@code NaN} if unsolvable)
   * @param residualDegrees wrapped disagreement {@code encoder2 - predictedEncoder2} in {@code
   *     [-180, 180)} degrees
   * @param secondBestResidualDegrees absolute residual of the runner-up branch in degrees ({@code
   *     POSITIVE_INFINITY} when only one candidate exists inside the search window)
   * @param encoder1Degrees normalized encoder 1 angle in {@code [0, 360)} degrees
   * @param encoder2Degrees normalized encoder 2 angle in {@code [0, 360)} degrees
   * @param valid {@code true} when a candidate was found and {@code |residualDegrees| <=
   *     maxResidualDeg}
   */
  public record Solution(
      double angleDegrees,
      double residualDegrees,
      double secondBestResidualDegrees,
      double encoder1Degrees,
      double encoder2Degrees,
      boolean valid) {}

  /** Utility class; not instantiable. */
  private DualEncoderMath() {}

  /**
   * Normalizes any angle in degrees into {@code [0.0, 360.0)}.
   *
   * @param degrees input angle in degrees
   * @return wrapped angle in {@code [0.0, 360.0)}
   */
  public static double normalizeDegrees360(double degrees) {
    double wrapped = degrees - kCircleDeg * Math.floor(degrees / kCircleDeg);
    return wrapped >= kCircleDeg ? 0.0 : wrapped;
  }

  /**
   * Wraps any angle in degrees into {@code [-180.0, 180.0)}.
   *
   * @param degrees input angle in degrees
   * @return wrapped angle in {@code [-180.0, 180.0)}
   */
  public static double wrapDegrees180(double degrees) {
    double wrapped = degrees - kCircleDeg * Math.floor(degrees / kCircleDeg + 0.5);
    return wrapped >= kHalfCircleDeg ? wrapped - kCircleDeg : wrapped;
  }

  /**
   * Computes the total unique unambiguous turret travel span (in degrees) before both encoders
   * simultaneously repeat the exact same reading pair.
   *
   * <p>For integer gear tooth counts {@code N1} and {@code N2} meshing with a turret gear of {@code
   * T} teeth, the exact CRT period is {@code lcm(N1, N2) / T * 360} degrees. For non-integer
   * continuous gear ratios, falls back to the first-order Vernier beat period {@code |N1 * N2 /
   * ((N1 - N2) * T)| * 360} degrees.
   *
   * @param turretGearTeeth tooth count (or pitch diameter) of the turret ring gear
   * @param encoder1GearTeeth tooth count (or pitch diameter) of encoder 1's gear
   * @param encoder2GearTeeth tooth count (or pitch diameter) of encoder 2's gear
   * @return unique unambiguous angular span in degrees
   * @throws IllegalArgumentException if any tooth count is non-positive or the two encoder gears
   *     are equal
   */
  public static double uniqueRangeDegrees(
      double turretGearTeeth, double encoder1GearTeeth, double encoder2GearTeeth) {
    validateGears(turretGearTeeth, encoder1GearTeeth, encoder2GearTeeth);
    if (isNearInteger(encoder1GearTeeth) && isNearInteger(encoder2GearTeeth)) {
      long n1 = Math.round(encoder1GearTeeth);
      long n2 = Math.round(encoder2GearTeeth);
      long lcm = (n1 / gcd(n1, n2)) * n2;
      return kCircleDeg * (lcm / turretGearTeeth);
    }
    double slope =
        (encoder1GearTeeth * encoder2GearTeeth)
            / ((encoder1GearTeeth - encoder2GearTeeth) * turretGearTeeth);
    return kCircleDeg * Math.abs(slope);
  }

  /**
   * Computes the wrapped disagreement between measured {@code encoder2Degrees} and the reading
   * predicted from {@code turretAngleDegrees}.
   *
   * @param turretAngleDegrees candidate or measured turret angle, in degrees
   * @param encoder2Degrees measured encoder 2 angle, in degrees (any wrap range)
   * @param turretGearTeeth tooth count of the turret ring gear
   * @param encoder2GearTeeth tooth count of encoder 2's gear
   * @return wrapped residual in {@code [-180, 180)} degrees
   */
  public static double encoder2ResidualDegrees(
      double turretAngleDegrees,
      double encoder2Degrees,
      double turretGearTeeth,
      double encoder2GearTeeth) {
    double ratio2 = turretGearTeeth / encoder2GearTeeth;
    return wrapDegrees180(normalizeDegrees360(encoder2Degrees) - turretAngleDegrees * ratio2);
  }

  /**
   * Solves the absolute turret angle in degrees from two geared absolute encoders over {@code
   * [minAngleDeg, maxAngleDeg]}.
   *
   * @param encoder1Degrees measured encoder 1 angle in degrees (accepts {@code [-180, 180)} or
   *     {@code [0, 360)})
   * @param encoder2Degrees measured encoder 2 angle in degrees (accepts {@code [-180, 180)} or
   *     {@code [0, 360)})
   * @param turretGearTeeth tooth count of the turret ring gear
   * @param encoder1GearTeeth tooth count of encoder 1's gear
   * @param encoder2GearTeeth tooth count of encoder 2's gear
   * @param minAngleDeg minimum physically reachable turret angle, in degrees
   * @param maxAngleDeg maximum physically reachable turret angle, in degrees
   * @param maxResidualDeg maximum acceptable {@code |residual|} in degrees for a valid reading
   * @return immutable {@link Solution} containing the fused angle, residual, and validity flag
   */
  public static Solution solveTurretAngleDegrees(
      double encoder1Degrees,
      double encoder2Degrees,
      double turretGearTeeth,
      double encoder1GearTeeth,
      double encoder2GearTeeth,
      double minAngleDeg,
      double maxAngleDeg,
      double maxResidualDeg) {
    validateGears(turretGearTeeth, encoder1GearTeeth, encoder2GearTeeth);
    if (!Double.isFinite(encoder1Degrees) || !Double.isFinite(encoder2Degrees)) {
      return invalidSolution(Double.NaN, Double.NaN);
    }
    double e1 = normalizeDegrees360(encoder1Degrees);
    double e2 = normalizeDegrees360(encoder2Degrees);
    double ratio1 = turretGearTeeth / encoder1GearTeeth;
    double ratio2 = turretGearTeeth / encoder2GearTeeth;
    double margin = Math.max(kMinSearchMarginDeg, kHalfCircleDeg / ratio1);
    double searchMin = Math.min(minAngleDeg, maxAngleDeg) - margin;
    double searchMax = Math.max(minAngleDeg, maxAngleDeg) + margin;
    int kMin = (int) Math.floor((searchMin * ratio1 - e1) / kCircleDeg) - 1;
    int kMax = (int) Math.ceil((searchMax * ratio1 - e1) / kCircleDeg) + 1;
    return searchBestCandidate(
        e1, e2, ratio1, ratio2, searchMin, searchMax, kMin, kMax, Math.max(0.0, maxResidualDeg));
  }

  /** Evaluates every integer revolution branch of encoder 1 and fuses the winning branch. */
  private static Solution searchBestCandidate(
      double e1,
      double e2,
      double ratio1,
      double ratio2,
      double searchMin,
      double searchMax,
      int kMin,
      int kMax,
      double maxResidualDeg) {
    double bestCandDeg = Double.NaN;
    double bestResidual = Double.NaN;
    double bestAbs = Double.POSITIVE_INFINITY;
    double secondBestAbs = Double.POSITIVE_INFINITY;
    for (int k1 = kMin; k1 <= kMax; k1++) {
      double candDeg = (kCircleDeg * k1 + e1) / ratio1;
      if (candDeg < searchMin || candDeg > searchMax) {
        continue;
      }
      double residual = wrapDegrees180(e2 - candDeg * ratio2);
      double absRes = Math.abs(residual);
      if (absRes < bestAbs) {
        secondBestAbs = bestAbs;
        bestAbs = absRes;
        bestCandDeg = candDeg;
        bestResidual = residual;
      } else if (absRes < secondBestAbs) {
        secondBestAbs = absRes;
      }
    }
    if (!Double.isFinite(bestCandDeg)) {
      return invalidSolution(e1, e2);
    }
    double denom = ratio1 * ratio1 + ratio2 * ratio2;
    double refinedDeg = bestCandDeg + (ratio2 / denom) * bestResidual;
    boolean valid = bestAbs <= maxResidualDeg;
    return new Solution(refinedDeg, bestResidual, secondBestAbs, e1, e2, valid);
  }

  /** Constructs an invalid {@link Solution} placeholder. */
  private static Solution invalidSolution(double e1, double e2) {
    return new Solution(Double.NaN, Double.NaN, Double.POSITIVE_INFINITY, e1, e2, false);
  }

  /** Validates positive distinct gear tooth counts. */
  private static void validateGears(double turretTeeth, double enc1Teeth, double enc2Teeth) {
    if (!Double.isFinite(turretTeeth) || turretTeeth <= 0.0) {
      throw new IllegalArgumentException("turretGearTeeth must be positive: " + turretTeeth);
    }
    if (!Double.isFinite(enc1Teeth) || enc1Teeth <= 0.0) {
      throw new IllegalArgumentException("encoder1GearTeeth must be positive: " + enc1Teeth);
    }
    if (!Double.isFinite(enc2Teeth) || enc2Teeth <= 0.0) {
      throw new IllegalArgumentException("encoder2GearTeeth must be positive: " + enc2Teeth);
    }
    if (Math.abs(enc1Teeth - enc2Teeth) < 1e-6) {
      throw new IllegalArgumentException(
          "encoder1GearTeeth and encoder2GearTeeth must differ for CRT disambiguation");
    }
  }

  /** Returns {@code true} when {@code value} lies within {@value #kIntegerTolerance} of an int. */
  private static boolean isNearInteger(double value) {
    return Math.abs(value - Math.rint(value)) <= kIntegerTolerance;
  }

  /** Computes greatest common divisor of two positive integers via Euclidean algorithm. */
  private static long gcd(long a, long b) {
    long x = Math.abs(a);
    long y = Math.abs(b);
    while (y != 0L) {
      long t = x % y;
      x = y;
      y = t;
    }
    return Math.max(1L, x);
  }
}
