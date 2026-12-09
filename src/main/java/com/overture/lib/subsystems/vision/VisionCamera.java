// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

/**
 * Package-private camera seam between {@link OverVision} and physical or simulated camera adapters
 * ({@link LimelightVisionCamera}, {@link PhotonVisionCamera}, and test fakes).
 */
interface VisionCamera {
  /** Per-loop chassis and robot state supplied to {@link #poll(Context)}. */
  record Context(
      double nowSeconds,
      boolean robotEnabled,
      boolean throttleWhenDisabled,
      Pose2d estimatedPose,
      ChassisSpeeds currentSpeeds,
      DoubleFunction<Optional<Pose2d>> historicalPoseLookup,
      Transform3d robotToCamera,
      boolean redAlliance) {

    /**
     * Convenience constructor defaulting {@code redAlliance} to {@code false} for camera unit tests
     * that do not exercise alliance pipeline switching.
     *
     * @param nowSeconds current monotonic timestamp, in seconds
     * @param robotEnabled {@code true} while robot is enabled
     * @param throttleWhenDisabled {@code true} when disabled thermal throttling is active
     * @param estimatedPose current estimated robot pose
     * @param currentSpeeds current robot-relative chassis velocities
     * @param historicalPoseLookup historical pose lookup by timestamp
     * @param robotToCamera current 3D transform from robot center to camera lens
     */
    Context(
        double nowSeconds,
        boolean robotEnabled,
        boolean throttleWhenDisabled,
        Pose2d estimatedPose,
        ChassisSpeeds currentSpeeds,
        DoubleFunction<Optional<Pose2d>> historicalPoseLookup,
        Transform3d robotToCamera) {
      this(
          nowSeconds,
          robotEnabled,
          throttleWhenDisabled,
          estimatedPose,
          currentSpeeds,
          historicalPoseLookup,
          robotToCamera,
          false);
    }
  }

  /** Single normalized AprilTag pose observation emitted by a camera adapter. */
  record Observation(
      Pose2d pose,
      double timestampSeconds,
      int tagCount,
      double avgTagDistMeters,
      double ambiguity,
      Translation2d targetCentroid,
      Pose3d[] targetPoses,
      boolean headingTrusted,
      double yawLatencySeconds) {}

  /** Result of one {@link #poll(Context)} pass: new observations and optional heading snap. */
  record PollResult(
      List<Observation> observations,
      Optional<Rotation2d> headingCorrection,
      boolean clearTargetPoses) {
    static final PollResult EMPTY = new PollResult(List.of(), Optional.empty(), false);
    static final PollResult NO_TAGS = new PollResult(List.of(), Optional.empty(), true);
  }

  /** Polls this camera for unread pose observations or a heading watchdog correction. */
  PollResult poll(Context ctx);

  /** Resets any internal gyro heading history buffer after a chassis heading snap. */
  default void resetHeadingData(double nowSeconds, Rotation2d heading) {}
}
