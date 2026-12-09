// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Moves field coordinates from one alliance to the other, and from one side of the field to the
 * other.
 *
 * <p>Robot code is written once, in blue alliance coordinates: the origin in the corner to the
 * right of the blue drivers, x growing towards the red wall and y growing to their left. {@code
 * flip} takes a position, heading, pose or field relative speed written that way and returns the
 * one that means the same thing for the red alliance, still measured from the blue origin.
 *
 * <p>This is the arithmetic PathPlanner's and BLine's FlippingUtil do, with the same field size, so
 * a target flipped here lands exactly where a path flipped by either of them does. It lives in the
 * library so that code which only aims at something does not depend on which path follower the
 * robot happens to use.
 */
public final class AllianceFlip {
  /** How the red half of the field is laid out relative to the blue half. */
  public enum FieldSymmetry {
    /**
     * The red half is the blue half turned 180 degrees about the middle of the field, so what is on
     * the blue drivers' left is on the red drivers' left too. 2022, 2025 and 2026 are like this.
     */
    ROTATIONAL,

    /**
     * The red half is the blue half seen in a mirror standing across the middle of the field, so
     * what is on the blue drivers' left is on the red drivers' right. 2023 and 2024 are like this.
     */
    MIRRORED
  }

  // The 2026 field. The size is the one PathPlanner and BLine use, on purpose: WPILib's AprilTag
  // layout says 16.541 by 8.069, and a millimetre is not worth flipping a target to a slightly
  // different place than the path that drives to it.
  private static FieldSymmetry symmetry = FieldSymmetry.ROTATIONAL;
  private static double fieldLength = 16.54;
  private static double fieldWidth = 8.07;

  /** Utility class; not instantiable. */
  private AllianceFlip() {}

  /**
   * Configures field symmetry and dimensions for a season other than the built-in default (2026
   * rotational field, {@code 16.54 m x 8.07 m}). Call this once at the start of the {@code Robot}
   * constructor when running at an off-season event on an older field layout.
   *
   * @param symmetry how the red half relates to the blue half
   * @param fieldLengthMeters the size of the field along x, from one alliance wall to the other
   * @param fieldWidthMeters the size of the field along y
   */
  public static void configure(
      FieldSymmetry symmetry, double fieldLengthMeters, double fieldWidthMeters) {
    AllianceFlip.symmetry = symmetry;
    fieldLength = fieldLengthMeters;
    fieldWidth = fieldWidthMeters;
  }

  /**
   * Returns how the red half of the field relates to the blue half. Use this when custom field math
   * needs to adapt to the configured season symmetry.
   *
   * @return the configured {@link FieldSymmetry}
   */
  public static FieldSymmetry getSymmetry() {
    return symmetry;
  }

  /**
   * Returns the configured field length along X (blue alliance wall to red alliance wall), in
   * meters. Use this when computing midline checks or bounding coordinates to the field.
   *
   * @return the field length, in meters
   */
  public static double getFieldLength() {
    return fieldLength;
  }

  /**
   * Returns the configured field width along Y (side wall to side wall), in meters. Use this when
   * computing field-centerlines or lateral field bounds.
   *
   * @return the field width, in meters
   */
  public static double getFieldWidth() {
    return fieldWidth;
  }

  /**
   * Unconditionally flips a field position from one alliance's half to the other. Use this when
   * precomputing red-side landmarks from blue constants; for runtime code that should follow the
   * current Driver Station alliance, prefer {@link #flipIfRed(Translation2d)}.
   *
   * @param position the position, in blue alliance coordinates (meters)
   * @return the matching position on the opposite alliance's side (meters)
   */
  public static Translation2d flip(Translation2d position) {
    return switch (symmetry) {
      case ROTATIONAL -> new Translation2d(
          fieldLength - position.getX(), fieldWidth - position.getY());
      case MIRRORED -> new Translation2d(fieldLength - position.getX(), position.getY());
    };
  }

  /**
   * Unconditionally flips a field heading to the opposite alliance. Use this when deriving red
   * headings directly; for runtime commands that should adapt automatically, prefer {@link
   * #flipIfRed(Rotation2d)}.
   *
   * @param rotation the heading, in blue alliance coordinates
   * @return the matching heading for the opposite alliance
   */
  public static Rotation2d flip(Rotation2d rotation) {
    return switch (symmetry) {
      case ROTATIONAL -> rotation.minus(Rotation2d.kPi);
      case MIRRORED -> Rotation2d.kPi.minus(rotation);
    };
  }

  /**
   * Unconditionally flips a field pose (both position and heading) to the opposite alliance. Use
   * this when building red-side reference poses; prefer {@link #flipIfRed(Pose2d)} in commands that
   * run for whichever alliance the robot is assigned.
   *
   * @param pose the pose, in blue alliance coordinates
   * @return the matching pose on the opposite alliance's side
   */
  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }

  /**
   * Unconditionally flips field-relative chassis speeds to the opposite alliance. Field relative
   * only (robot-relative speeds mean the same thing on both alliances and must not be flipped). Use
   * this when converting blue-authored field velocity vectors for red.
   *
   * @param fieldSpeeds the field-relative speeds, in blue alliance coordinates
   * @return the matching field-relative speeds for the opposite alliance
   */
  public static ChassisSpeeds flip(ChassisSpeeds fieldSpeeds) {
    return switch (symmetry) {
      case ROTATIONAL -> new ChassisSpeeds(
          -fieldSpeeds.vxMetersPerSecond,
          -fieldSpeeds.vyMetersPerSecond,
          fieldSpeeds.omegaRadiansPerSecond);
      case MIRRORED -> new ChassisSpeeds(
          -fieldSpeeds.vxMetersPerSecond,
          fieldSpeeds.vyMetersPerSecond,
          -fieldSpeeds.omegaRadiansPerSecond);
    };
  }

  /**
   * Returns a blue-alliance position flipped for Red when on the Red alliance, or unchanged when on
   * Blue. Call this at runtime (inside commands or suppliers, not in static constants) whenever
   * aiming at a scoring target or passing spot defined in blue coordinates.
   *
   * @param bluePosition the position, in blue alliance coordinates (meters)
   * @return the position for the current alliance (meters)
   */
  public static Translation2d flipIfRed(Translation2d bluePosition) {
    return UtilityFunctions.isRedAlliance() ? flip(bluePosition) : bluePosition;
  }

  /**
   * Returns a blue-alliance heading flipped for Red when on the Red alliance, or unchanged when on
   * Blue. Call this at runtime when snapping the chassis to a field angle (such as facing a scoring
   * wall or feeder station) using {@code SwerveChassis.aimAt(...)}.
   *
   * @param blueRotation the heading, in blue alliance coordinates
   * @return the heading for the current alliance
   */
  public static Rotation2d flipIfRed(Rotation2d blueRotation) {
    return UtilityFunctions.isRedAlliance() ? flip(blueRotation) : blueRotation;
  }

  /**
   * Returns a blue-alliance pose flipped for Red when on the Red alliance, or unchanged when on
   * Blue. Call this at runtime for auto-alignment targets, starting poses, or scoring waypoints
   * defined once in blue coordinates.
   *
   * @param bluePose the pose, in blue alliance coordinates
   * @return the pose for the current alliance
   */
  public static Pose2d flipIfRed(Pose2d bluePose) {
    return UtilityFunctions.isRedAlliance() ? flip(bluePose) : bluePose;
  }

  /**
   * Returns blue-alliance field-relative speeds flipped for Red when on the Red alliance, or
   * unchanged when on Blue. Call this at runtime when commanding fixed field-relative motion in
   * autonomous or assisted maneuvers.
   *
   * @param blueFieldSpeeds the field-relative speeds, in blue alliance coordinates
   * @return the field-relative speeds for the current alliance
   */
  public static ChassisSpeeds flipIfRed(ChassisSpeeds blueFieldSpeeds) {
    return UtilityFunctions.isRedAlliance() ? flip(blueFieldSpeeds) : blueFieldSpeeds;
  }

  /**
   * Mirrors a position across the left-right centerline while staying on the same alliance half.
   * Use this to derive a right-side scoring or passing point from a left-side point before calling
   * {@link #flipIfRed(Translation2d)}.
   *
   * @param position the position on one side of the field (meters)
   * @return the mirrored position on the opposite side wall of the same alliance half (meters)
   */
  public static Translation2d mirrorLeftRight(Translation2d position) {
    return new Translation2d(position.getX(), fieldWidth - position.getY());
  }

  /**
   * Mirrors a heading across the left-right centerline while staying on the same alliance half. Use
   * this when deriving symmetric left/right intake or scoring headings on the same alliance.
   *
   * @param rotation the heading on one side of the field
   * @return the mirrored heading
   */
  public static Rotation2d mirrorLeftRight(Rotation2d rotation) {
    return rotation.unaryMinus();
  }

  /**
   * Mirrors a pose across the left-right centerline while staying on the same alliance half. Use
   * this to create a symmetric right-side waypoint or auto-align pose from a left-side definition.
   *
   * @param pose the pose on one side of the field
   * @return the mirrored pose on the same alliance half
   */
  public static Pose2d mirrorLeftRight(Pose2d pose) {
    return new Pose2d(mirrorLeftRight(pose.getTranslation()), mirrorLeftRight(pose.getRotation()));
  }
}
