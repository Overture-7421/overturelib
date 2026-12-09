// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import java.util.Objects;

/**
 * Pure stateless pose-alignment tolerance math used by {@link StartPoseAlert} and readiness checks.
 *
 * <p>All linear distances are in meters and all angles in radians.
 */
public final class PoseToleranceMath {
  /**
   * Result of comparing an estimated pose against an expected pose.
   *
   * @param positionErrorMeters Euclidean translation disagreement, in meters
   * @param headingErrorRadians wrapped signed heading disagreement in {@code [-pi, pi]} radians
   * @param aligned {@code true} when both position and heading errors are within tolerance
   */
  public record Evaluation(
      double positionErrorMeters, double headingErrorRadians, boolean aligned) {}

  /** Utility class; not instantiable. */
  private PoseToleranceMath() {}

  /**
   * Compares {@code estimatedPose} against {@code expectedPose} using Euclidean translation and
   * wrapped heading tolerances.
   *
   * @param estimatedPose current fused field pose
   * @param expectedPose expected starting or goal field pose
   * @param positionToleranceMeters maximum allowed translation disagreement, in meters
   * @param headingToleranceRadians maximum allowed absolute wrapped heading disagreement, in
   *     radians
   * @return position error, heading error, and alignment status
   */
  public static Evaluation evaluate(
      Pose2d estimatedPose,
      Pose2d expectedPose,
      double positionToleranceMeters,
      double headingToleranceRadians) {
    Objects.requireNonNull(estimatedPose, "estimatedPose");
    Objects.requireNonNull(expectedPose, "expectedPose");
    double dx = expectedPose.getX() - estimatedPose.getX();
    double dy = expectedPose.getY() - estimatedPose.getY();
    double posErr = Math.hypot(dx, dy);
    double headErr =
        MathUtil.angleModulus(
            expectedPose.getRotation().minus(estimatedPose.getRotation()).getRadians());
    boolean aligned =
        posErr <= Math.max(0.0, positionToleranceMeters)
            && Math.abs(headErr) <= Math.max(0.0, headingToleranceRadians);
    return new Evaluation(posErr, headErr, aligned);
  }
}
