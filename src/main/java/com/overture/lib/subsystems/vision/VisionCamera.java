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
  record Context(
      double nowSeconds,
      boolean robotEnabled,
      boolean throttleWhenDisabled,
      Pose2d estimatedPose,
      ChassisSpeeds currentSpeeds,
      DoubleFunction<Optional<Pose2d>> historicalPoseLookup,
      Transform3d robotToCamera) {}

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

  record PollResult(
      List<Observation> observations,
      Optional<Rotation2d> headingCorrection,
      boolean clearTargetPoses) {
    static final PollResult EMPTY = new PollResult(List.of(), Optional.empty(), false);
    static final PollResult NO_TAGS = new PollResult(List.of(), Optional.empty(), true);
  }

  PollResult poll(Context ctx);

  default void resetHeadingData(double nowSeconds, Rotation2d heading) {}
}
