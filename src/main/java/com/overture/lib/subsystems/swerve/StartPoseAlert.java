// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Disabled-mode starting-line placement monitor inspired by Team 1678 and Team 254 pit/field setup
 * checks.
 *
 * <p>While disabled, compares the chassis's live vision-fused pose against the selected autonomous
 * routine's expected starting pose and raises a Driver Station {@link Alert} whenever translation
 * or heading disagrees beyond the configured tolerances. Clears automatically as soon as the robot
 * is enabled, the robot is positioned within tolerance, or the expected pose supplier returns
 * {@code null}.
 */
public final class StartPoseAlert implements AutoCloseable {
  private final Supplier<Pose2d> estimatedPoseSupplier;
  private final Supplier<Pose2d> expectedStartPoseSupplier;
  private final BooleanSupplier enabledSupplier;
  private final double positionToleranceMeters;
  private final double headingToleranceRadians;
  private final Alert mismatchAlert;

  private boolean mismatchActive = false;
  private double lastPositionErrorMeters = 0.0;
  private double lastHeadingErrorRadians = 0.0;

  /**
   * Creates a start-pose monitor. Prefer {@link SwerveChassis#startPoseAlert(Supplier, double,
   * Rotation2d)} so {@code SwerveChassis.periodic()} polls and disposes of it automatically.
   *
   * @param estimatedPoseSupplier supplier returning the live fused robot pose
   * @param expectedStartPoseSupplier supplier returning the selected auto's expected starting pose
   *     (may return {@code null} when no start pose is selected)
   * @param enabledSupplier supplier returning {@code true} when the robot is enabled
   * @param positionToleranceMeters maximum allowed starting-line translation error, in meters
   * @param headingTolerance maximum allowed starting-line heading error
   */
  public StartPoseAlert(
      Supplier<Pose2d> estimatedPoseSupplier,
      Supplier<Pose2d> expectedStartPoseSupplier,
      BooleanSupplier enabledSupplier,
      double positionToleranceMeters,
      Rotation2d headingTolerance) {
    this.estimatedPoseSupplier =
        Objects.requireNonNull(estimatedPoseSupplier, "estimatedPoseSupplier");
    this.expectedStartPoseSupplier =
        Objects.requireNonNull(expectedStartPoseSupplier, "expectedStartPoseSupplier");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
    if (!Double.isFinite(positionToleranceMeters) || positionToleranceMeters < 0.0) {
      throw new IllegalArgumentException("positionToleranceMeters must be finite and >= 0");
    }
    this.positionToleranceMeters = positionToleranceMeters;
    this.headingToleranceRadians =
        Math.abs(Objects.requireNonNull(headingTolerance, "headingTolerance").getRadians());
    this.mismatchAlert =
        new Alert(
            "Auto",
            "Start pose mismatch"
                + ": "
                + "Estimated robot pose disagrees with selected auto start pose",
            Alert.AlertType.kError);
  }

  /**
   * Evaluates starting-pose alignment, updates the Driver Station alert, and logs diagnostics under
   * {@code /Swerve/StartPoseAlert/}. Called automatically by {@link SwerveChassis#periodic()} when
   * created via {@link SwerveChassis#startPoseAlert}.
   */
  public void update() {
    if (enabledSupplier.getAsBoolean()) {
      clearMismatch();
      return;
    }
    Pose2d expected = expectedStartPoseSupplier.get();
    Pose2d estimated = estimatedPoseSupplier.get();
    if (expected == null || estimated == null) {
      clearMismatch();
      return;
    }
    PoseToleranceMath.Evaluation eval =
        PoseToleranceMath.evaluate(
            estimated, expected, positionToleranceMeters, headingToleranceRadians);
    lastPositionErrorMeters = eval.positionErrorMeters();
    lastHeadingErrorRadians = eval.headingErrorRadians();
    mismatchActive = !eval.aligned();
    mismatchAlert.set(mismatchActive);
    logState();
  }

  /**
   * Returns {@code true} when the robot is disabled and its estimated pose disagrees with the
   * expected start pose beyond tolerance. Use this to drive field-setup LEDs (for example, flashing
   * red until field crew lines up the bumpers).
   *
   * @return {@code true} while a start-pose mismatch alert is active
   */
  public boolean isMismatchActive() {
    return mismatchActive;
  }

  /**
   * Returns {@code true} when no mismatch alert is active. Use this for a green "auto ready" LED
   * indicator on the starting line.
   *
   * @return {@code true} when start pose is aligned (or robot is enabled / no pose selected)
   */
  public boolean isAligned() {
    return !mismatchActive;
  }

  /**
   * Returns the most recently evaluated translation error from the expected start pose, in meters.
   *
   * @return translation disagreement, in meters
   */
  public double getPositionErrorMeters() {
    return lastPositionErrorMeters;
  }

  /**
   * Returns the most recently evaluated wrapped heading error from the expected start pose, in
   * radians.
   *
   * @return signed heading disagreement, in radians
   */
  public double getHeadingErrorRadians() {
    return lastHeadingErrorRadians;
  }

  /** Releases the underlying Driver Station {@link Alert} resource. */
  @Override
  public void close() {
    mismatchAlert.close();
  }

  /** Resets alert state when enabled or when no expected start pose is supplied. */
  private void clearMismatch() {
    mismatchActive = false;
    lastPositionErrorMeters = 0.0;
    lastHeadingErrorRadians = 0.0;
    mismatchAlert.set(false);
    logState();
  }

  /** Publishes alignment status and errors through {@link Logging}. */
  private void logState() {
    Logging.logBoolean("/Swerve/StartPoseAlert/Mismatch", mismatchActive, Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/StartPoseAlert/PositionErrorMeters",
        lastPositionErrorMeters,
        "m",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/StartPoseAlert/HeadingErrorDeg",
        Units.radiansToDegrees(lastHeadingErrorRadians),
        "deg",
        Logging.Destination.BOTH);
  }
}
