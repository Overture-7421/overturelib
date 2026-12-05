// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;

/**
 * Package-private camera seam between {@link OverVision} and physical or simulated camera adapters
 * ({@link LimelightVisionCamera}, {@link PhotonVisionCamera}, and test fakes).
 */
interface VisionCamera {
  /** Shared per-loop robot context passed to every camera adapter on {@link #poll(Context)}. */
  record Context(
      double nowSeconds,
      boolean robotEnabled,
      boolean throttleWhenDisabled,
      Pose2d estimatedPose,
      Transform3d robotToCamera) {}

  /** Optional MegaTag1 heading-watchdog observation emitted by Limelight adapters in MT2 mode. */
  record WatchdogReading(Pose2d pose, double timestampSeconds, int tagCount) {}

  /** Normalized robot-pose observation ready for {@link OverVision} fusion and telemetry. */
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

  /** Result of polling one camera for a single robot period. */
  record PollResult(
      List<Observation> observations, WatchdogReading watchdog, boolean clearTargetPoses) {
    static final PollResult EMPTY = new PollResult(List.of(), null, false);
    static final PollResult NO_TAGS = new PollResult(List.of(), null, true);
  }

  /** Polls the camera for any new normalized observations on this tick. */
  PollResult poll(Context ctx);

  /** Called when the chassis heading is reset (used by PhotonVision trig-solve heading history). */
  default void resetHeadingData(double nowSeconds, Rotation2d heading) {}
}
