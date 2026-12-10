// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Pure math for finding a turret's exact multi-turn absolute angle using two absolute encoders on
 * differently sized gears -- a technique known as <em>Vernier gearing</em> or the <em>Chinese
 * Remainder Theorem (CRT)</em> (used on v1 turreted Shelby and Overture Katana).
 *
 * <p>Why two encoders? A single absolute encoder (like a CANcoder) repeats its 0-to-360-degree
 * reading every time its gear makes one full turn. If your turret can spin more than one full
 * rotation of that encoder gear (for example, {@code -205 deg} to {@code +205 deg}), one encoder
 * alone cannot tell which full turn the turret is on when the robot powers up. By meshing a second
 * encoder with a <em>different</em> tooth count to the same turret ring gear, the pair of readings
 * stays unique across multiple full turret rotations -- just like the hour and minute hands on a
 * clock tell you both the hour and minute at a glance.
 *
 * <p>This solver checks every possible whole-turn count ({@code k1}) of encoder 1 inside the
 * turret's travel range {@code [minAngleDeg, maxAngleDeg]}, picks the one whose predicted encoder 2
 * angle agrees best with the real encoder 2 reading (smallest <em>residual</em>), blends both
 * sensors together using <em>inverse-variance weighting</em> (giving more weight to the encoder
 * with the finer gear ratio so small measurement noise cancels out), and flags a fault if the
 * encoders disagree (for example, after a slipped gear or wrong magnet offset).
 */
public final class DualEncoderMath {
  private static final double kCircleDeg = 360.0;
  private static final double kHalfCircleDeg = 180.0;
  private static final double kMinSearchMarginDeg = 15.0;
  private static final double kIntegerTolerance = 1e-6;

  /**
   * Immutable result from solving a turret's absolute angle from two geared absolute encoders.
   *
   * @param angleDegrees best combined absolute turret angle in degrees (or {@code NaN} if no valid
   *     candidate existed)
   * @param residualDegrees signed disagreement {@code encoder2 - predictedEncoder2} wrapped to
   *     {@code [-180, 180)} degrees; near {@code 0 deg} when both gears are healthy and properly
   *     zeroed, large when a gear skipped teeth or a magnet offset is wrong
   * @param secondBestResidualDegrees absolute residual (in degrees) of the second-closest turn
   *     candidate, showing the <em>ambiguity margin</em> (how much worse the next-best guess was;
   *     larger is safer, {@code POSITIVE_INFINITY} when only one candidate fits in range)
   * @param encoder1Degrees encoder 1's angle normalized into {@code [0, 360)} degrees
   * @param encoder2Degrees encoder 2's angle normalized into {@code [0, 360)} degrees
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

  /** Utility class with only static helper methods; cannot be instantiated. */
  private DualEncoderMath() {}

  /**
   * Wraps any angle in degrees into the standard circle range {@code [0.0, 360.0)} (for example,
   * {@code -90 -> 270} and {@code 450 -> 90}). Used so CANcoders configured for {@code [-180, 180)}
   * and CANcoders configured for {@code [0, 360)} behave identically.
   *
   * @param degrees input angle in degrees
   * @return equivalent angle in {@code [0.0, 360.0)}
   */
  public static double normalizeDegrees360(double degrees) {
    double wrapped = degrees - kCircleDeg * Math.floor(degrees / kCircleDeg);
    return wrapped >= kCircleDeg ? 0.0 : wrapped;
  }

  /**
   * Wraps any angle in degrees into the shortest signed range {@code [-180.0, 180.0)} (for example,
   * {@code 350 -> -10} and {@code -190 -> +170}). Useful for measuring the shortest angular
   * difference between two headings without jumping across 0/360 degrees.
   *
   * @param degrees input angle in degrees
   * @return equivalent signed angle in {@code [-180.0, 180.0)}
   */
  public static double wrapDegrees180(double degrees) {
    double wrapped = degrees - kCircleDeg * Math.floor(degrees / kCircleDeg + 0.5);
    return wrapped >= kHalfCircleDeg ? wrapped - kCircleDeg : wrapped;
  }

  /**
   * Calculates the maximum total turret travel span (in degrees) that this gear pair can uniquely
   * identify before both encoders repeat the exact same pair of readings at the same time.
   *
   * <p>Your turret's physical travel ({@code maxAngleDeg - minAngleDeg}) MUST be smaller than this
   * number, otherwise two different turret positions would produce identical encoder readings and
   * the robot could boot at the wrong angle. For integer tooth counts {@code N1} and {@code N2} on
   * a {@code T}-tooth turret ring gear, the exact Chinese Remainder Theorem (CRT) repeat period is
   * {@code lcm(N1, N2) / T * 360} degrees (where {@code lcm} is the least common multiple). For
   * example, Shelby's 100T turret with 28T and 26T encoder gears has {@code lcm(28, 26) = 364},
   * giving {@code 364 / 100 * 360 = 1310.4 deg} of unique range.
   *
   * @param turretGearTeeth tooth count (or pitch diameter) of the main turret ring gear
   * @param encoder1GearTeeth tooth count (or pitch diameter) of encoder 1's gear
   * @param encoder2GearTeeth tooth count (or pitch diameter) of encoder 2's gear
   * @return total unambiguous angular span in degrees before readings repeat
   * @throws IllegalArgumentException if any tooth count is non-positive or both encoder gears have
   *     the same tooth count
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
   * Computes the <em>residual</em> (angular disagreement) between what encoder 2 actually reads and
   * what encoder 2 <em>should</em> read if the turret were at {@code turretAngleDegrees}.
   *
   * <p>A residual close to {@code 0 deg} means both encoders agree; a large residual means a gear
   * has slipped, a pulley belt jumped, or one encoder's magnet offset needs recalibration.
   *
   * @param turretAngleDegrees guessed or solved turret angle, in degrees
   * @param encoder2Degrees measured encoder 2 angle, in degrees (any wrap range)
   * @param turretGearTeeth tooth count of the main turret ring gear
   * @param encoder2GearTeeth tooth count of encoder 2's gear
   * @return signed disagreement wrapped into {@code [-180, 180)} degrees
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
   * Solves the turret's exact unwrapped absolute angle (in degrees) from two geared absolute
   * encoders over the physical travel range {@code [minAngleDeg, maxAngleDeg]}.
   *
   * <p>Works for any pair of distinct gear tooth counts (including asymmetric travel ranges like
   * {@code [-219, +207] deg}) and smoothly handles the 0/360-degree wrap boundary on both encoders.
   *
   * @param encoder1Degrees measured angle of encoder 1 in degrees ({@code [-180, 180)} or {@code
   *     [0, 360)} both work)
   * @param encoder2Degrees measured angle of encoder 2 in degrees ({@code [-180, 180)} or {@code
   *     [0, 360)} both work)
   * @param turretGearTeeth tooth count of the main turret ring gear
   * @param encoder1GearTeeth tooth count of encoder 1's gear
   * @param encoder2GearTeeth tooth count of encoder 2's gear
   * @param minAngleDeg minimum physically reachable turret angle, in degrees
   * @param maxAngleDeg maximum physically reachable turret angle, in degrees
   * @param maxResidualDeg maximum allowed {@code |residual|} in degrees before marking the solution
   *     invalid (slipped-gear safety gate)
   * @return immutable {@link Solution} containing the combined turret angle, residual, and validity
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

  /**
   * Tests every whole-turn count {@code k1} of encoder 1 inside the search window, picks the branch
   * with the smallest encoder-2 residual, and blends both sensors to reduce measurement noise.
   */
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

  /** Builds a failed {@link Solution} marked {@code valid = false} when inputs cannot be solved. */
  private static Solution invalidSolution(double e1, double e2) {
    return new Solution(Double.NaN, Double.NaN, Double.POSITIVE_INFINITY, e1, e2, false);
  }

  /** Checks that all three gear tooth counts are positive and the two encoder gears differ. */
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

  /** Returns {@code true} when {@code value} is effectively a whole number (within 1e-6). */
  private static boolean isNearInteger(double value) {
    return Math.abs(value - Math.rint(value)) <= kIntegerTolerance;
  }

  /**
   * Computes the <em>greatest common divisor (GCD)</em> of two whole numbers using Euclid's
   * algorithm, used to find the exact least common multiple of integer gear tooth counts.
   */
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
