// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.math.ShotSolver;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Non-requiring shoot-on-the-move aiming command backed by {@link ShotSolver}.
 *
 * <p>Layers a self-expiring {@link SpeedModifier} onto {@link SwerveChassis} that computes a fresh
 * {@link ShotSolution} every tick, applies optional translation scaling, drives chassis heading
 * with full first- and second-order moving-target feedforwards through {@link
 * SwerveChassis#calculateHeadingOmega}, and exposes {@link #getLatestSolution()} and {@link
 * #isWithinMissRadius(double)} for shooter/hood/indexer coordination.
 */
public final class AimAtMovingTargetCommand extends Command {
  /** Exponential filter weight suppressing raw 1-tick wheel-encoder acceleration noise. */
  private static final double kAccelFilterAlpha = 0.20;

  private final SwerveChassis chassis;
  private final ShotSolver solver;
  private final Supplier<Translation2d> targetSupplier;
  private final double translationScale;

  private volatile ShotSolution latestSolution;
  private double filteredAx = 0.0;
  private double filteredAy = 0.0;

  /**
   * Creates a moving-target aiming command with full driver translation speed ({@code
   * translationScale = 1.0}). Prefer {@link SwerveChassis#aimAtMovingTarget(ShotSolver, Supplier)}
   * in robot code.
   *
   * @param chassis target swerve chassis
   * @param solver configured shoot-on-the-move solver
   * @param targetSupplier supplier returning the stationary field target coordinate, in meters
   */
  public AimAtMovingTargetCommand(
      SwerveChassis chassis, ShotSolver solver, Supplier<Translation2d> targetSupplier) {
    this(chassis, solver, targetSupplier, 1.0);
  }

  /**
   * Creates a moving-target aiming command that also scales driver translation by {@code
   * translationScale}. Prefer {@link SwerveChassis#aimAtMovingTarget(ShotSolver, Supplier, double)}
   * in robot code.
   *
   * @param chassis target swerve chassis
   * @param solver configured shoot-on-the-move solver
   * @param targetSupplier supplier returning the stationary field target coordinate, in meters
   * @param translationScale multiplier applied to robot-frame X/Y velocity while aiming
   */
  public AimAtMovingTargetCommand(
      SwerveChassis chassis,
      ShotSolver solver,
      Supplier<Translation2d> targetSupplier,
      double translationScale) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    this.solver = Objects.requireNonNull(solver, "solver");
    this.targetSupplier = Objects.requireNonNull(targetSupplier, "targetSupplier");
    this.translationScale = Double.isFinite(translationScale) ? translationScale : 1.0;
  }

  @Override
  public void initialize() {
    latestSolution = null;
    filteredAx = 0.0;
    filteredAy = 0.0;
  }

  @Override
  public void execute() {
    Translation2d target = targetSupplier.get();
    if (target == null) {
      return;
    }
    chassis.addSpeedModifier((desired, state) -> applyAim(desired, state, target));
  }

  @Override
  public void end(boolean interrupted) {
    latestSolution = null;
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns the most recent {@link ShotSolution} computed during execution, or {@code null} before
   * the first flush tick. Use this to feed {@code virtualDistanceMeters()} into flywheel and hood
   * lookup tables.
   *
   * @return latest moving-target shot solution, or {@code null} if not yet evaluated
   */
  public ShotSolution getLatestSolution() {
    return latestSolution;
  }

  /**
   * Returns whether the latest shot solution is valid and predicted to land within {@code
   * maxMissMeters} of the real target at the chassis's current heading. Use this to gate feeding
   * game pieces into the shooter.
   *
   * @param maxMissMeters maximum allowed landing miss radius, in meters
   * @return {@code true} when predicted miss distance is within {@code maxMissMeters}
   */
  public boolean isWithinMissRadius(double maxMissMeters) {
    return latestSolution != null
        && latestSolution.isWithinMissRadius(
            chassis.getEstimatedPose().getRotation(), maxMissMeters);
  }

  /** Solves the shot for this tick, updates {@code desired}, and publishes telemetry. */
  private void applyAim(ChassisSpeeds desired, ChassisState state, Translation2d realTarget) {
    ShotSolution solution = solveWithoutSelfOmegaFeedback(state, realTarget);
    latestSolution = solution;
    desired.vxMetersPerSecond *= translationScale;
    desired.vyMetersPerSecond *= translationScale;
    if (solution.valid()) {
      desired.omegaRadiansPerSecond =
          chassis.calculateHeadingOmega(
              state,
              solution.aimHeading(),
              solution.aimOmegaRadPerSec(),
              solution.aimAlphaRadPerSec2());
    }
    logSolution(solution, state.pose().getRotation());
  }

  /**
   * Solves the moving-target lead without feeding the chassis's own transient yaw rate back through
   * {@code omega x r}, which would otherwise destabilize off-center chassis-aimed shooters.
   */
  private ShotSolution solveWithoutSelfOmegaFeedback(ChassisState state, Translation2d realTarget) {
    ChassisSpeeds measured = state.measuredSpeeds();
    ChassisAccels smoothAccel = filterAccels(state.measuredAccels());
    ChassisSpeeds transOnly =
        new ChassisSpeeds(measured.vxMetersPerSecond, measured.vyMetersPerSecond, 0.0);
    ShotSolution base =
        solver.solveFromRobotRelative(state.pose(), transOnly, smoothAccel, realTarget);
    if (!base.valid()
        || solver.getRobotToShooterMeters().getNorm() < 1e-4
        || Math.abs(base.aimOmegaRadPerSec()) < 1e-3) {
      return base;
    }
    ChassisSpeeds steadySpeeds =
        new ChassisSpeeds(
            measured.vxMetersPerSecond, measured.vyMetersPerSecond, base.aimOmegaRadPerSec());
    return solver.solveFromRobotRelative(state.pose(), steadySpeeds, smoothAccel, realTarget);
  }

  /** Applies first-order exponential smoothing to raw per-tick chassis linear accelerations. */
  private ChassisAccels filterAccels(ChassisAccels raw) {
    if (raw == null) {
      return new ChassisAccels();
    }
    double ax = Double.isFinite(raw.axMetersPerSecondSquared) ? raw.axMetersPerSecondSquared : 0.0;
    double ay = Double.isFinite(raw.ayMetersPerSecondSquared) ? raw.ayMetersPerSecondSquared : 0.0;
    filteredAx += kAccelFilterAlpha * (ax - filteredAx);
    filteredAy += kAccelFilterAlpha * (ay - filteredAy);
    return new ChassisAccels(filteredAx, filteredAy, 0.0);
  }

  /** Publishes virtual target, range, flight time, and predicted miss through {@link Logging}. */
  private void logSolution(ShotSolution solution, Rotation2d currentHeading) {
    Logging.logStruct(
        "/Swerve/ShotSolver/VirtualTarget",
        Pose2d.struct,
        new Pose2d(solution.virtualTargetMeters(), solution.aimHeading()),
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/ShotSolver/VirtualDistanceMeters",
        solution.virtualDistanceMeters(),
        "m",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/ShotSolver/TimeOfFlightSec",
        solution.timeOfFlightSeconds(),
        "s",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/ShotSolver/PredictedMissMeters",
        solution.predictedMissMeters(currentHeading),
        "m",
        Logging.Destination.LOG_ONLY);
  }
}
