// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Objects;

/**
 * Year-agnostic geometric definition of a narrow field passage (such as a trench, bridge, or
 * under-structure lane) used by {@link CorridorAssistCommand}.
 *
 * <p>All coordinates and lengths are in meters in the WPILib blue-origin field frame. Use {@link
 * #between(Translation2d, Translation2d, double, double, double)} for the common case where the
 * heading snaps along the corridor centerline, and {@link #rotated180(double, double)} or {@link
 * #mirroredAcrossWidth(double)} to generate alliance/field-symmetric copies without duplicating
 * coordinates.
 *
 * @param startMeters centerline start coordinate, in field meters
 * @param endMeters centerline end coordinate, in field meters
 * @param halfWidthMeters half-width of the passage around the centerline, in meters
 * @param captureDistanceMeters approach margin outside the passage where assist blends in, in
 *     meters
 * @param snapHeading nominal field heading aligned with the passage
 * @param bidirectional {@code true} to snap to whichever of {@code snapHeading} or {@code
 *     snapHeading + 180 deg} is closer to the robot's current heading
 * @param maxSpeedMps maximum linear speed while inside the corridor ({@link
 *     Double#POSITIVE_INFINITY} for uncapped), in m/s
 */
public record FieldCorridor(
    Translation2d startMeters,
    Translation2d endMeters,
    double halfWidthMeters,
    double captureDistanceMeters,
    Rotation2d snapHeading,
    boolean bidirectional,
    double maxSpeedMps) {

  /**
   * Validates corridor geometry and numeric bounds.
   *
   * @param startMeters centerline start coordinate in field meters
   * @param endMeters centerline end coordinate in field meters
   * @param halfWidthMeters corridor half-width in meters
   * @param captureDistanceMeters approach capture margin in meters
   * @param snapHeading aligned corridor heading
   * @param bidirectional true to allow both snapHeading and snapHeading + pi
   * @param maxSpeedMps speed cap inside the corridor in m/s
   */
  public FieldCorridor {
    Objects.requireNonNull(startMeters, "startMeters");
    Objects.requireNonNull(endMeters, "endMeters");
    Objects.requireNonNull(snapHeading, "snapHeading");
    if (startMeters.getDistance(endMeters) < 1e-4) {
      throw new IllegalArgumentException("startMeters and endMeters must be distinct");
    }
    if (!Double.isFinite(halfWidthMeters) || halfWidthMeters <= 0.0) {
      throw new IllegalArgumentException("halfWidthMeters must be finite and > 0");
    }
    if (!Double.isFinite(captureDistanceMeters) || captureDistanceMeters < 0.0) {
      throw new IllegalArgumentException("captureDistanceMeters must be finite and >= 0");
    }
    if (Double.isNaN(maxSpeedMps) || maxSpeedMps <= 0.0) {
      throw new IllegalArgumentException("maxSpeedMps must be > 0 or POSITIVE_INFINITY");
    }
  }

  /**
   * Builds a bidirectional corridor whose snap heading runs directly from {@code startMeters} to
   * {@code endMeters}. Use this to declare tunnels, trenches, or narrow field lanes in one line.
   *
   * @param startMeters centerline start coordinate, in field meters
   * @param endMeters centerline end coordinate, in field meters
   * @param halfWidthMeters half-width of the corridor, in meters
   * @param captureDistanceMeters approach blend distance outside the corridor, in meters
   * @param maxSpeedMps speed cap inside the corridor (or {@link Double#POSITIVE_INFINITY}), in m/s
   * @return configured bidirectional field corridor
   */
  public static FieldCorridor between(
      Translation2d startMeters,
      Translation2d endMeters,
      double halfWidthMeters,
      double captureDistanceMeters,
      double maxSpeedMps) {
    Objects.requireNonNull(startMeters, "startMeters");
    Objects.requireNonNull(endMeters, "endMeters");
    Rotation2d heading =
        (endMeters.minus(startMeters).getNorm() > 1e-6
            ? endMeters.minus(startMeters).getAngle()
            : Rotation2d.kZero);
    return new FieldCorridor(
        startMeters, endMeters, halfWidthMeters, captureDistanceMeters, heading, true, maxSpeedMps);
  }

  /**
   * Returns a copy of this corridor rotated 180 degrees around the center of a field with
   * dimensions {@code fieldLengthMeters x fieldWidthMeters} (standard rotational alliance
   * symmetry). Use this to build the opposite-alliance corridor from blue-side coordinates.
   *
   * @param fieldLengthMeters total field X length, in meters
   * @param fieldWidthMeters total field Y width, in meters
   * @return rotationally symmetric corridor
   */
  public FieldCorridor rotated180(double fieldLengthMeters, double fieldWidthMeters) {
    Translation2d newStart =
        new Translation2d(
            fieldLengthMeters - startMeters.getX(), fieldWidthMeters - startMeters.getY());
    Translation2d newEnd =
        new Translation2d(
            fieldLengthMeters - endMeters.getX(), fieldWidthMeters - endMeters.getY());
    return new FieldCorridor(
        newStart,
        newEnd,
        halfWidthMeters,
        captureDistanceMeters,
        snapHeading.plus(Rotation2d.kPi),
        bidirectional,
        maxSpeedMps);
  }

  /**
   * Returns a copy of this corridor mirrored across the field width midline ({@code y ->
   * fieldWidthMeters - y}). Use this to generate the matching right/left lane on the same alliance
   * side.
   *
   * @param fieldWidthMeters total field Y width, in meters
   * @return width-mirrored corridor
   */
  public FieldCorridor mirroredAcrossWidth(double fieldWidthMeters) {
    Translation2d newStart =
        new Translation2d(startMeters.getX(), fieldWidthMeters - startMeters.getY());
    Translation2d newEnd = new Translation2d(endMeters.getX(), fieldWidthMeters - endMeters.getY());
    return new FieldCorridor(
        newStart,
        newEnd,
        halfWidthMeters,
        captureDistanceMeters,
        snapHeading.unaryMinus(),
        bidirectional,
        maxSpeedMps);
  }
}
