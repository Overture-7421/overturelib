// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.energy.SupplyCurrentPolicy;
import com.overture.lib.subsystems.CoastPolicy;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Preferences;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Package-private match-wide operating policy module owned by {@link ChassisControlLoop}.
 *
 * <p>Owns only match- and disabled-mode policies outside the inner control step: carpet-grip
 * persistence in {@link Preferences}, shared disabled {@link CoastPolicy}, whole-robot {@link
 * EnergyBudget} registration and {@link SupplyCurrentPolicy} per-motor limiting, and disabled-mode
 * {@link StartPoseAlert} checks.
 */
final class ChassisMatchPolicy implements AutoCloseable {
  private static final String kPersistedGripKey = "OvertureLib/Swerve/EstimatedMu";
  private static final double kStopLinearThresholdMps = 0.05;
  private static final double kStopOmegaThresholdRadPerSec = 0.15;
  private static final double kMinDriveSupplyFloorPerMotorAmps = 15.0;

  private final EnergyBudget energyBudget;
  private final SupplyCurrentPolicy driveSupplyPolicy;
  private final CoastPolicy coastPolicy = new CoastPolicy();
  private final List<StartPoseAlert> startPoseAlerts = new ArrayList<>(2);
  private final double minDrivetrainBudgetAmps;
  private final double maxDrivetrainBudgetAmps;
  private boolean appliedNeutralCoast = false;

  /**
   * Constructs match-wide grip, coast, energy, and start-pose alert policies for {@code config}.
   */
  ChassisMatchPolicy(SwerveChassisConfig config, DrivetrainIO io, ChassisProfile profile) {
    this.minDrivetrainBudgetAmps = config.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = config.maxDrivetrainBudgetAmps;
    this.energyBudget = new EnergyBudget(config.mainBreakerRatingAmps, config.totalCurrentSupplier);
    double nominalPerMotorSupplyA = profile.supplyCurrentLimitAmps();
    double minPerMotorA =
        Math.max(kMinDriveSupplyFloorPerMotorAmps, config.minDrivetrainBudgetAmps / 4.0);
    double maxPerMotorA = Math.max(config.maxDrivetrainBudgetAmps / 4.0, nominalPerMotorSupplyA);
    this.driveSupplyPolicy =
        new SupplyCurrentPolicy(4, minPerMotorA, maxPerMotorA, nominalPerMotorSupplyA);
    this.energyBudget.registerConsumer(
        "Drivetrain",
        EnergyBudget.kPriorityDrivetrain,
        Math.max(40.0, config.minDrivetrainBudgetAmps),
        Math.max(config.maxDrivetrainBudgetAmps, 4.0 * nominalPerMotorSupplyA),
        totalAmps ->
            driveSupplyPolicy
                .evaluateTotalAllowanceAmps(totalAmps)
                .ifPresent(io::setDriveSupplyCurrentLimit));
  }

  /** Restores any persisted carpet grip estimate into {@code dynamics} at startup. */
  void restorePersistedGrip(DrivetrainDynamics dynamics, ChassisProfile profile) {
    if (Preferences.containsKey(kPersistedGripKey)) {
      dynamics.setEstimatedMu(Preferences.getDouble(kPersistedGripKey, profile.defaultCoF()));
    }
  }

  /** Persists the session's learned carpet grip to {@link Preferences} on enabled->disabled. */
  void persistGripOnDisable(DrivetrainDynamics dynamics) {
    double prev =
        Preferences.containsKey(kPersistedGripKey)
            ? Preferences.getDouble(kPersistedGripKey, Double.NaN)
            : Double.NaN;
    double next = dynamics.finishSessionAndComputePersistedMu(prev);
    if (Double.isFinite(next)) {
      Preferences.setDouble(kPersistedGripKey, next);
    }
  }

  /** Clears any persisted carpet grip key from {@link Preferences}. */
  void clearPersistedGrip() {
    Preferences.remove(kPersistedGripKey);
  }

  /** Evaluates the shared {@link CoastPolicy} and dispatches neutral-mode changes to {@code io}. */
  void updateCoastState(boolean enabled, ChassisSpeeds speeds, double dt, DrivetrainIO io) {
    boolean stopped =
        StandstillMath.isStopped(
            speeds.vxMetersPerSecond,
            speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond,
            kStopLinearThresholdMps,
            kStopOmegaThresholdRadPerSec);
    boolean wantCoast = coastPolicy.update(enabled, stopped, dt);
    if (wantCoast != appliedNeutralCoast) {
      appliedNeutralCoast = wantCoast;
      io.setNeutralCoast(wantCoast);
    }
  }

  /** Updates {@link EnergyBudget} thermal breaker model and feeds its ceiling into dynamics. */
  void updateEnergyBudget(
      DrivetrainDynamics dynamics, double[] driveSupplyCurrentsA, double dt, double now) {
    double driveSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      driveSupplyA += Math.max(0.0, driveSupplyCurrentsA[i]);
    }
    double combinedBudgetA =
        energyBudget.update(
            dynamics.getBatterySagBudgetA(),
            driveSupplyA,
            minDrivetrainBudgetAmps,
            maxDrivetrainBudgetAmps,
            dt,
            now);
    dynamics.setExternalCurrentBudgetCeilingAmps(combinedBudgetA);
  }

  /** Registers a {@link StartPoseAlert} polled automatically on each periodic tick. */
  StartPoseAlert registerStartPoseAlert(
      Supplier<Pose2d> currentPoseSupplier,
      Supplier<Pose2d> expectedStartPose,
      BooleanSupplier enabledSupplier,
      double positionToleranceMeters,
      Rotation2d headingTolerance) {
    StartPoseAlert alert =
        new StartPoseAlert(
            currentPoseSupplier,
            expectedStartPose,
            enabledSupplier,
            positionToleranceMeters,
            headingTolerance);
    startPoseAlerts.add(alert);
    return alert;
  }

  /** Polls all registered {@link StartPoseAlert}s on each periodic cycle. */
  void pollStartPoseAlerts() {
    for (int i = 0; i < startPoseAlerts.size(); i++) {
      startPoseAlerts.get(i).update();
    }
  }

  /** Sets the desired disabled-mode neutral coast request. */
  void setCoastRequest(CoastRequest request) {
    coastPolicy.setRequest(request);
  }

  /** Returns the active disabled-mode coast request policy. */
  CoastRequest getCoastRequest() {
    return coastPolicy.getRequest();
  }

  /** Returns whether the coast policy currently commands Coast neutral mode. */
  boolean isCoasting() {
    return coastPolicy.isCoasting();
  }

  /** Returns whether Coast neutral mode has been applied to hardware. */
  boolean isAppliedNeutralCoast() {
    return appliedNeutralCoast;
  }

  /** Returns the whole-robot {@link EnergyBudget}. */
  EnergyBudget getEnergyBudget() {
    return energyBudget;
  }

  /** Reports non-drivetrain mechanism supply current usage into {@link EnergyBudget}. */
  void reportCurrentUsage(String subsystemName, double supplyCurrentAmps) {
    energyBudget.reportCurrentUsage(subsystemName, supplyCurrentAmps);
  }

  /** Releases thermal breaker alert and all start-pose alert resources. */
  @Override
  public void close() {
    energyBudget.close();
    for (int i = 0; i < startPoseAlerts.size(); i++) {
      startPoseAlerts.get(i).close();
    }
    startPoseAlerts.clear();
  }
}
