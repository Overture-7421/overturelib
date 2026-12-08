// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Objects;

/**
 * A single AprilTag pose observation handed to {@link SlipAwarePoseEstimator}.
 *
 * <p>Carries the geometry and quality metadata the estimator needs to shape its measurement
 * covariance along the camera's line of sight, inflate cross-range uncertainty when rotating with a
 * delayed yaw (Limelight MegaTag2), gate outliers, and learn small camera mounting offsets.
 *
 * @param pose estimated field-to-robot pose
 * @param timestampSeconds capture timestamp in the monotonic/FPGA timebase, in seconds
 * @param cameraId non-negative index identifying which camera produced this observation
 * @param robotToCamera planar transform from the robot center to the camera mount
 * @param tagCount number of AprilTags used to compute {@code pose}
 * @param avgTagDistanceMeters mean distance from the camera/robot to the observed tags, in meters
 * @param ambiguity pose ambiguity reported by PnP in {@code [0, 1]} ({@code 0} when constrained by
 *     gyro or multi-tag)
 * @param tagCentroidField average field translation of the observed tags, used to orient range vs
 *     cross-range uncertainty; {@code null} falls back to the camera's optical axis
 * @param headingTrusted whether {@code pose.getRotation()} was solved independently of the robot's
 *     gyro (true for multi-tag PnP and MegaTag1; false for MegaTag2 and gyro-trig single-tag)
 * @param yawLatencySeconds staleness of the robot yaw used inside a gyro-constrained solve such as
 *     Limelight MegaTag2, in seconds ({@code 0} when not applicable)
 * @param trustScale per-camera trust multiplier ({@code 1.0} = default, {@code > 1.0} trusts this
 *     camera more, {@code < 1.0} trusts it less)
 */
public record VisionMeasurement(
    Pose2d pose,
    double timestampSeconds,
    int cameraId,
    Transform2d robotToCamera,
    int tagCount,
    double avgTagDistanceMeters,
    double ambiguity,
    Translation2d tagCentroidField,
    boolean headingTrusted,
    double yawLatencySeconds,
    double trustScale) {

  /**
   * Validates non-null required geometry fields and clamps numeric bounds to safe values. Built
   * automatically by {@link com.overture.lib.subsystems.vision.OverVision}; construct directly only
   * when feeding a custom vision source into {@code SwerveChassis.addVisionMeasurement}.
   *
   * @param pose estimated field-to-robot pose
   * @param timestampSeconds capture timestamp in the FPGA timebase, in seconds
   * @param cameraId non-negative index identifying which camera produced this observation
   * @param robotToCamera planar transform from the robot center to the camera mount
   * @param tagCount number of AprilTags used to compute {@code pose}
   * @param avgTagDistanceMeters mean distance from the camera/robot to the observed tags, in meters
   * @param ambiguity pose ambiguity reported by PnP in {@code [0, 1]}
   * @param tagCentroidField average field translation of observed tags, or {@code null}
   * @param headingTrusted whether {@code pose.getRotation()} was solved independently of the gyro
   * @param yawLatencySeconds staleness of robot yaw in a gyro-constrained solve, in seconds
   * @param trustScale per-camera trust multiplier ({@code 1.0} = nominal)
   */
  public VisionMeasurement {
    Objects.requireNonNull(pose, "pose");
    Objects.requireNonNull(robotToCamera, "robotToCamera");
    cameraId = Math.max(0, cameraId);
    tagCount = Math.max(0, tagCount);
    avgTagDistanceMeters = Math.max(0.0, avgTagDistanceMeters);
    ambiguity = Double.isFinite(ambiguity) ? Math.max(0.0, ambiguity) : 1.0;
    yawLatencySeconds = Double.isFinite(yawLatencySeconds) ? Math.max(0.0, yawLatencySeconds) : 0.0;
    trustScale = Double.isFinite(trustScale) && trustScale > 0.0 ? trustScale : 1.0;
  }
}
