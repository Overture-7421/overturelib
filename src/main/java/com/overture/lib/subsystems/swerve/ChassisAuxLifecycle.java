// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.subsystems.swerve.ChassisIntentBuffer.ControlIntent;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.WheelTarget;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.Preferences;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Package-private auxiliary lifecycle helper owned internally by {@link ChassisControlLoop}:
 * manages carpet-grip persistence, {@link CoastPolicy} transitions, {@link EnergyBudget} thermal
 * allocation, disabled-mode {@link StartPoseAlert} checks, and the 100 Hz HAL {@link Notifier}
 * lifecycle.
 */
final class ChassisAuxLifecycle implements AutoCloseable {
  private static final String kPersistedGripKey = "OvertureLib/Swerve/EstimatedMu";

  private final EnergyBudget energyBudget;
  private final CoastPolicy coastPolicy = new CoastPolicy();
  private final YawRateDamper yawRateDamper;
  private final List<StartPoseAlert> startPoseAlerts = new ArrayList<>(2);
  private final AtomicBoolean highRateRunning = new AtomicBoolean(false);
  private final double minDrivetrainBudgetAmps;
  private final double maxDrivetrainBudgetAmps;
  private boolean appliedNeutralCoast = false;
  private Notifier highRateNotifier;

  /** Constructs auxiliary power, coast, yaw-damping, and alert helpers for {@code config}. */
  ChassisAuxLifecycle(
      SwerveChassisConfig config,
      DrivetrainIO io,
      ChassisProfile profile,
      BooleanSupplier teleopSupplier) {
    this.yawRateDamper = new YawRateDamper(config.yawRateDampingConfig, teleopSupplier);
    this.minDrivetrainBudgetAmps = config.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = config.maxDrivetrainBudgetAmps;
    this.energyBudget = new EnergyBudget(config.mainBreakerRatingAmps, config.totalCurrentSupplier);
    double nominalPerMotorSupplyA = profile.supplyCurrentLimitAmps();
    this.energyBudget.registerConsumer(
        "Drivetrain",
        EnergyBudget.kPriorityDrivetrain,
        Math.max(40.0, config.minDrivetrainBudgetAmps),
        Math.max(config.maxDrivetrainBudgetAmps, 4.0 * nominalPerMotorSupplyA),
        totalAmps -> io.setDriveSupplyCurrentLimit(Math.max(15.0, totalAmps / 4.0)));
  }

  /** Creates {@link DrivetrainDynamics} seeded with initial measured wheel angles. */
  static DrivetrainDynamics createDynamics(
      SwerveChassisConfig config,
      ChassisProfile profile,
      SwerveDriveKinematics kinematics,
      SwerveModuleState[] initialStates) {
    Rotation2d[] initAngles = {
      initialStates[0].angle, initialStates[1].angle, initialStates[2].angle, initialStates[3].angle
    };
    return new DrivetrainDynamics(
        profile,
        kinematics,
        config.batteryVoltageFloorV,
        config.minDrivetrainBudgetAmps,
        config.maxDrivetrainBudgetAmps,
        config.brakeDragKSAmps,
        config.brakeDragKVAmpsPerWheelRps,
        initAngles);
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

  /** Evaluates {@link CoastPolicy}, resets yaw damper when disabled, and dispatches coast mode. */
  void updateCoastState(boolean enabled, ChassisSpeeds speeds, double dt, DrivetrainIO io) {
    if (!enabled) {
      yawRateDamper.reset();
    }
    boolean wantCoast =
        coastPolicy.update(
            enabled,
            speeds.vxMetersPerSecond,
            speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond,
            dt);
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

  /** Sets the desired disabled-mode neutral coast policy. */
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

  /** Converts dynamics {@link ModuleCommand}s into swerve {@link WheelTarget}s in place. */
  static void copyWheelTargets(
      ModuleCommand[] cmds, WheelTarget[] outTargets, SwerveModuleState[] outStates) {
    for (int i = 0; i < 4; i++) {
      ModuleCommand mc = cmds[i];
      outStates[i] = mc.targetState();
      outTargets[i] =
          new WheelTarget(
              mc.targetState(),
              mc.azimuthVelocityRadPerSec(),
              mc.wheelAccelMps2(),
              mc.feedforwardStatorAmps(),
              mc.feedforwardVolts());
    }
  }

  /** Returns a defensive copy of the four measured swerve module positions. */
  static SwerveModulePosition[] copyModulePositions(SwerveModulePosition[] src) {
    SwerveModulePosition[] copy = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      copy[i] = new SwerveModulePosition(src[i].distanceMeters, src[i].angle);
    }
    return copy;
  }

  /** Returns the built-in 100 Hz teleop gyro yaw-rate damper. */
  YawRateDamper yawRateDamper() {
    return yawRateDamper;
  }

  /** Applies built-in 100 Hz teleop gyro yaw-rate damping to {@code desired}. */
  ChassisSpeeds applyYawRateDamping(
      ChassisSpeeds desired,
      boolean enabled,
      ControlIntent intent,
      DrivetrainIO.Inputs ioInputs,
      ChassisState state) {
    return yawRateDamper.apply(
        desired,
        enabled,
        intent,
        ioInputs.gyroOmegaRadPerSec,
        state.measuredSpeeds().omegaRadiansPerSecond,
        state.dtSeconds());
  }

  /** Publishes chassis telemetry and per-loop high-rate step cadence. */
  void publishTelemetry(
      ChassisTelemetry telemetry,
      ChassisState state,
      Pose2d latestPose,
      ChassisSpeeds currentSpeeds,
      Translation2d activeCor,
      DrivetrainDynamics dynamics,
      SlipAwarePoseEstimator odometry,
      int odometrySamples,
      DrivetrainIO.Inputs ioInputs,
      SwerveModuleState[] lastCommandedStates,
      DrivetrainIO io,
      int controlSteps) {
    telemetry.publishAll(
        state.timestampSeconds(),
        latestPose,
        currentSpeeds,
        activeCor,
        dynamics,
        odometry,
        odometrySamples,
        appliedNeutralCoast,
        ioInputs,
        lastCommandedStates,
        io);
    Logging.logDouble(
        "/Swerve/LoopTime/ControlStepsPerLoop",
        controlSteps,
        "count",
        Logging.Destination.LOG_ONLY);
    yawRateDamper.logTelemetry();
  }

  /** Starts the HAL {@link Notifier} running {@code tickCallback} when {@code rateHz > 50}. */
  void startHighRateNotifier(double rateHz, Runnable tickCallback) {
    if (rateHz <= 50.0 + 1e-6 || !highRateRunning.compareAndSet(false, true)) {
      return;
    }
    highRateNotifier =
        new Notifier(
            () -> {
              if (highRateRunning.get()) {
                tickCallback.run();
              }
            });
    highRateNotifier.setName("OvertureSwerveControl100Hz");
    highRateNotifier.startPeriodic(1.0 / rateHz);
  }

  /** Stops and closes the high-rate HAL {@link Notifier} if started. */
  void stopHighRateNotifier() {
    highRateRunning.set(false);
    if (highRateNotifier != null) {
      highRateNotifier.stop();
      highRateNotifier.close();
      highRateNotifier = null;
    }
  }

  /** Releases notifier, thermal breaker alert, and all start-pose alert resources. */
  @Override
  public void close() {
    stopHighRateNotifier();
    energyBudget.close();
    for (int i = 0; i < startPoseAlerts.size(); i++) {
      startPoseAlerts.get(i).close();
    }
    startPoseAlerts.clear();
  }
}
