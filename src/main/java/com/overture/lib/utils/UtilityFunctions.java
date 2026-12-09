// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import com.overture.lib.subsystems.swerve.SwerveChassis;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;

/** Assorted helpers used across robot code. */
public final class UtilityFunctions {
  /** Utility class; not instantiable. */
  private UtilityFunctions() {}

  /**
   * Returns whether the Driver Station reports that the robot is on the Red alliance. Use this when
   * flipping teleop drive inputs for the driver's perspective, configuring path-follower alliance
   * flipping, or choosing alliance-specific LED colors.
   *
   * @return {@code true} if on Red, {@code false} if on Blue or if the alliance is not yet known
   */
  public static boolean isRedAlliance() {
    return DriverStation.getAlliance()
        .map(alliance -> alliance == DriverStation.Alliance.Red)
        .orElse(false);
  }

  /**
   * Returns the straight-line distance in meters from the chassis's estimated pose to {@code
   * targetPose}. Use this for shooter range checks, auto-align arrival checks, or triggering
   * pre-spinning when approaching a scoring target.
   *
   * @param chassis the chassis to measure from
   * @param targetPose the field pose to measure to
   * @return Euclidean distance in meters
   */
  public static double getDistanceToChassis(SwerveChassis chassis, Pose2d targetPose) {
    return chassis.getEstimatedPose().getTranslation().getDistance(targetPose.getTranslation());
  }
}
