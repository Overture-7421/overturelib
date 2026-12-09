// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.ChassisForces;
import com.overture.lib.subsystems.swerve.CollisionDetector;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * Pure in-process closed-loop swerve drivetrain dynamics module.
 *
 * <p>Consolidates measured acceleration filtering, collision detection, online carpet grip
 * estimation, battery current budgeting, sustained-stall protection, directional closed-loop
 * setpoint anti-windup, traction/COM-constrained setpoint generation, and single-pass per-wheel
 * feedforward resolution behind one deterministic interface.
 */
public final class DrivetrainDynamics {
  private static final Rotation2d[] kXModeAngles = {
    Rotation2d.fromDegrees(45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(45)
  };

  // Sensor filtering & grip update gating.
  private static final double kCollisionThresholdGs = 1.5;
  private static final double kCollisionHoldSeconds = 0.25;
  private static final double kAccelFilterTimeConstantSeconds = 0.02;
  private static final double kMinGripUpdateBatteryVolts = 8.0;

  /**
   * Ready-to-send closed-loop command for a single swerve module.
   *
   * @param targetState desired wheel linear velocity and azimuth angle
   * @param azimuthVelocityRadPerSec analytical steer angular velocity feedforward, in rad/s
   * @param wheelAccelMps2 commanded longitudinal wheel acceleration feedforward, in m/s^2
   * @param feedforwardStatorAmps traction- and budget-clamped stator current feedforward for
   *     TorqueCurrentFOC, in amps
   * @param feedforwardVolts resistive voltage feedforward for VelocityVoltage fallback, in volts
   */
  public record ModuleCommand(
      SwerveModuleState targetState,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double feedforwardStatorAmps,
      double feedforwardVolts) {}

  /**
   * Output of one {@link #step} call containing feasible chassis speeds, resolved per-module
   * commands, and live estimator telemetry.
   *
   * @param setpointSpeeds traction- and battery-feasible robot-relative chassis velocities
   * @param moduleCommands 4-element array of per-module commands (FL, FR, BL, BR)
   * @param estimatedMu active carpet friction coefficient {@code mu}
   * @param estimatedBatteryResistanceOhm estimated battery internal resistance in ohms
   * @param currentBudgetA active total drivetrain supply-current budget in amps
   * @param colliding {@code true} if the collision detector hold window is currently active
   * @param estimatedSupplyCurrentA predicted drivetrain supply current draw for this step, in amps
   */
  public record StepResult(
      ChassisSpeeds setpointSpeeds,
      ModuleCommand[] moduleCommands,
      double estimatedMu,
      double estimatedBatteryResistanceOhm,
      double currentBudgetA,
      boolean colliding,
      double estimatedSupplyCurrentA) {}

  private final SwerveSetpointGenerator setpointGenerator;
  private final GripEstimator gripEstimator;
  private final BatteryBudget batteryBudget;
  private final CollisionDetector collisionDetector =
      new CollisionDetector(kCollisionThresholdGs, kCollisionHoldSeconds);
  private final StallGuard stallGuard = new StallGuard();
  private final SetpointReanchor reanchor;
  private final ModuleCommandResolver commandResolver;
  private final double brakeDragKSAmps;
  private final double brakeDragKVAmpsPerWheelRps;

  private SwerveSetpoint currentSetpoint;
  private double filteredAccelX = 0.0;
  private double filteredAccelY = 0.0;
  private double externalCurrentCeilingA = Double.POSITIVE_INFINITY;

  /**
   * Constructs a {@code DrivetrainDynamics} pipeline. Created internally by {@code SwerveChassis};
   * construct directly when testing vehicle physics, stall protection, or setpoint anti-windup in
   * isolation.
   *
   * @param profile physical drivetrain specification
   * @param kinematics matching 4-module swerve kinematics
   * @param batteryVoltageFloorV minimum target battery voltage under load, in volts
   * @param minBudgetA minimum drivetrain supply-current budget, in amps
   * @param maxBudgetA maximum drivetrain supply-current budget, in amps
   * @param brakeDragKSAmps drive Slot 1 static current cancelled during active braking, in amps
   * @param brakeDragKVAmpsPerWheelRps drive Slot 1 viscous current cancelled during braking, in
   *     A/rps
   * @param initialModuleAngles initial measured angles of the four swerve modules
   */
  public DrivetrainDynamics(
      ChassisProfile profile,
      SwerveDriveKinematics kinematics,
      double batteryVoltageFloorV,
      double minBudgetA,
      double maxBudgetA,
      double brakeDragKSAmps,
      double brakeDragKVAmpsPerWheelRps,
      Rotation2d[] initialModuleAngles) {
    ChassisProfile checkedProfile = Objects.requireNonNull(profile, "profile");
    SwerveDriveKinematics checkedKinematics = Objects.requireNonNull(kinematics, "kinematics");
    this.setpointGenerator = new SwerveSetpointGenerator(checkedProfile, checkedKinematics);
    this.gripEstimator = new GripEstimator(checkedProfile);
    this.batteryBudget = new BatteryBudget(batteryVoltageFloorV, minBudgetA, maxBudgetA);
    this.reanchor = new SetpointReanchor(checkedKinematics);
    this.brakeDragKSAmps = Math.max(0.0, brakeDragKSAmps);
    this.brakeDragKVAmpsPerWheelRps = Math.max(0.0, brakeDragKVAmpsPerWheelRps);
    this.commandResolver =
        new ModuleCommandResolver(
            checkedProfile, this.brakeDragKSAmps, this.brakeDragKVAmpsPerWheelRps);
    this.currentSetpoint =
        SwerveSetpoint.stationary(
            Objects.requireNonNull(initialModuleAngles, "initialModuleAngles"),
            checkedProfile.massKg());
  }

  /**
   * Feeds fresh per-loop sensor measurements into the collision detector, acceleration filter,
   * online carpet grip estimator, and battery budgeter. Call once per loop before {@link #step}
   * (handled automatically by {@code SwerveChassis.periodic()}).
   *
   * @param measuredStates measured module velocities (FL, FR, BL, BR)
   * @param measuredSpeeds measured robot-relative chassis velocities
   * @param measuredAccels differentiated robot-relative chassis accelerations
   * @param driveStatorCurrentsA measured drive stator currents in amps (length 4)
   * @param driveSupplyCurrentsA measured drive supply currents in amps (length 4)
   * @param batteryVoltageV live battery voltage in volts
   * @param gyroOmegaRadPerSec measured yaw angular velocity in rad/s
   * @param imuLinearAccelRobot gravity-compensated robot-frame IMU acceleration in m/s^2 (nullable
   *     or NaN when unavailable)
   * @param dtSeconds measured elapsed period in seconds
   * @param timestampSeconds current monotonic timestamp in seconds
   */
  public void observeSensors(
      SwerveModuleState[] measuredStates,
      ChassisSpeeds measuredSpeeds,
      ChassisAccels measuredAccels,
      double[] driveStatorCurrentsA,
      double[] driveSupplyCurrentsA,
      double batteryVoltageV,
      double gyroOmegaRadPerSec,
      Translation2d imuLinearAccelRobot,
      double dtSeconds,
      double timestampSeconds) {
    double accelMag =
        updateAccelerationAndCollisions(
            measuredSpeeds, measuredAccels, imuLinearAccelRobot, dtSeconds, timestampSeconds);
    if (!collisionDetector.isColliding(timestampSeconds)
        && batteryVoltageV >= kMinGripUpdateBatteryVolts) {
      gripEstimator.update(
          measuredStates,
          driveStatorCurrentsA,
          currentSetpoint.wheelNormalLoadsN,
          gyroOmegaRadPerSec,
          accelMag,
          dtSeconds);
    }
    updateBatteryBudget(batteryVoltageV, driveSupplyCurrentsA);
  }

  /** Updates collision detection and filtered robot-frame acceleration; returns IMU accel norm. */
  private double updateAccelerationAndCollisions(
      ChassisSpeeds measuredSpeeds,
      ChassisAccels measuredAccels,
      Translation2d imuLinearAccelRobot,
      double dtSeconds,
      double timestampSeconds) {
    double ax = imuLinearAccelRobot != null ? imuLinearAccelRobot.getX() : Double.NaN;
    double ay = imuLinearAccelRobot != null ? imuLinearAccelRobot.getY() : Double.NaN;
    double accelMag =
        (Double.isFinite(ax) && Double.isFinite(ay)) ? TractionMath.norm(ax, ay) : Double.NaN;
    if (Double.isFinite(accelMag)) {
      collisionDetector.update(accelMag / ChassisProfile.kGravityMps2, timestampSeconds);
    }

    double rawAx =
        Double.isFinite(ax)
            ? ax
            : measuredAccels.axMetersPerSecondSquared
                - measuredSpeeds.omegaRadiansPerSecond * measuredSpeeds.vyMetersPerSecond;
    double rawAy =
        Double.isFinite(ay)
            ? ay
            : measuredAccels.ayMetersPerSecondSquared
                + measuredSpeeds.omegaRadiansPerSecond * measuredSpeeds.vxMetersPerSecond;
    double accelAlpha =
        MathUtil.clamp(dtSeconds / (kAccelFilterTimeConstantSeconds + dtSeconds), 0.25, 0.75);
    filteredAccelX += accelAlpha * (rawAx - filteredAccelX);
    filteredAccelY += accelAlpha * (rawAy - filteredAccelY);

    if (!Double.isFinite(accelMag)) {
      double estMag = TractionMath.norm(filteredAccelX, filteredAccelY);
      collisionDetector.update(estMag / ChassisProfile.kGravityMps2, timestampSeconds);
    }
    return accelMag;
  }

  /** Sums positive per-module supply currents and updates the online battery budgeter. */
  private void updateBatteryBudget(double batteryVoltageV, double[] driveSupplyCurrentsA) {
    double totalDriveSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      totalDriveSupplyA += Math.max(0.0, driveSupplyCurrentsA[i]);
    }
    batteryBudget.update(batteryVoltageV, totalDriveSupplyA);
  }

  /**
   * Advances the physics pipeline by one control loop, applying stall protection, setpoint
   * anti-windup, traction/COM/battery-constrained setpoint generation, and per-wheel feedforward
   * clamping. Called automatically by {@code SwerveChassis.flushOutputs()}.
   *
   * @param desiredSpeeds requested robot-relative chassis velocities
   * @param measuredSpeeds current measured robot-relative chassis velocities
   * @param centerOfRotation active robot-frame pivot point in meters (nullable for robot center)
   * @param xMode {@code true} to lock wheels into a 45-degree defensive X pattern
   * @param batteryVoltageV live battery voltage in volts
   * @param dtSeconds elapsed period in seconds
   * @param timestampSeconds current monotonic timestamp in seconds
   * @return feasible setpoint speeds, resolved per-module commands, and live estimator telemetry
   */
  public StepResult step(
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean xMode,
      double batteryVoltageV,
      double dtSeconds,
      double timestampSeconds) {
    return step(
        desiredSpeeds,
        measuredSpeeds,
        centerOfRotation,
        xMode,
        batteryVoltageV,
        dtSeconds,
        timestampSeconds,
        ChassisForces.ZERO);
  }

  /**
   * Advances the physics pipeline by one control loop with optional external robot-relative force
   * feedforward (such as PathPlanner/Choreo per-wheel forces or {@code DriveToPose} acceleration
   * feedforward). External forces are blended without double-counting inertia and remain subject to
   * live tire-grip and supply-current clamping.
   *
   * @param desiredSpeeds requested robot-relative chassis velocities
   * @param measuredSpeeds current measured robot-relative chassis velocities
   * @param centerOfRotation active robot-frame pivot point in meters (nullable for robot center)
   * @param xMode {@code true} to lock wheels into a 45-degree defensive X pattern
   * @param batteryVoltageV live battery voltage in volts
   * @param dtSeconds elapsed period in seconds
   * @param timestampSeconds current monotonic timestamp in seconds
   * @param externalForces optional robot-relative chassis or per-wheel force feedforward (nullable)
   * @return feasible setpoint speeds, resolved per-module commands, and live estimator telemetry
   */
  public StepResult step(
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean xMode,
      double batteryVoltageV,
      double dtSeconds,
      double timestampSeconds,
      ChassisForces externalForces) {
    boolean colliding = collisionDetector.isColliding(timestampSeconds);
    if (xMode) {
      return buildXModeStep(colliding);
    }

    Translation2d cor = centerOfRotation != null ? centerOfRotation : Translation2d.kZero;
    double mu = gripEstimator.getEstimatedMu();
    double[] gripScale = gripEstimator.getWheelGripScale();
    double effectiveBudgetA =
        stallGuard.applyBudgetCap(getCurrentBudgetA(), desiredSpeeds, measuredSpeeds, dtSeconds);
    return stepNormalMotion(
        desiredSpeeds,
        measuredSpeeds,
        cor,
        colliding,
        batteryVoltageV,
        dtSeconds,
        mu,
        gripScale,
        effectiveBudgetA,
        externalForces);
  }

  /** Re-anchors, generates the feasible setpoint, and resolves module feedforward commands. */
  private StepResult stepNormalMotion(
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds measuredSpeeds,
      Translation2d cor,
      boolean colliding,
      double batteryVoltageV,
      double dtSeconds,
      double mu,
      double[] gripScale,
      double effectiveBudgetA,
      ChassisForces externalForces) {
    SwerveSetpoint seed =
        reanchor.reanchor(currentSetpoint, desiredSpeeds, measuredSpeeds, cor, colliding);
    currentSetpoint =
        setpointGenerator.generate(
            seed, desiredSpeeds, dtSeconds, batteryVoltageV, mu, effectiveBudgetA, gripScale, cor);
    ModuleCommand[] commands =
        commandResolver.resolve(
            currentSetpoint,
            filteredAccelX,
            filteredAccelY,
            batteryVoltageV,
            mu,
            gripScale,
            effectiveBudgetA,
            externalForces);
    return new StepResult(
        currentSetpoint.chassisSpeeds,
        commands,
        mu,
        batteryBudget.getEstimatedResistanceOhm(),
        getCurrentBudgetA(),
        colliding,
        currentSetpoint.estimatedDrivetrainSupplyCurrentA);
  }

  /** Builds a zero-speed 45-degree X-mode wheel-lock step and resets the stall timer. */
  private StepResult buildXModeStep(boolean colliding) {
    stallGuard.reset();
    SwerveModuleState[] xStates = new SwerveModuleState[4];
    ModuleCommand[] cmds = new ModuleCommand[4];
    for (int i = 0; i < 4; i++) {
      xStates[i] = new SwerveModuleState(0.0, kXModeAngles[i]);
      cmds[i] = new ModuleCommand(xStates[i], 0.0, 0.0, 0.0, 0.0);
    }
    currentSetpoint =
        new SwerveSetpoint(
            new ChassisSpeeds(),
            xStates,
            new double[4],
            new double[4],
            currentSetpoint.wheelNormalLoadsN,
            0.0);
    return new StepResult(
        currentSetpoint.chassisSpeeds,
        cmds,
        gripEstimator.getEstimatedMu(),
        batteryBudget.getEstimatedResistanceOhm(),
        batteryBudget.getCurrentBudgetA(),
        colliding,
        0.0);
  }

  /**
   * Returns whether a recent impact is still being held by the collision detector at {@code
   * timestampSeconds}.
   *
   * @param timestampSeconds current monotonic timestamp in seconds
   * @return {@code true} while the collision hold flag is raised
   */
  public boolean isColliding(double timestampSeconds) {
    return collisionDetector.isColliding(timestampSeconds);
  }

  /**
   * Returns the current online-estimated tire-carpet friction coefficient ({@code mu}).
   *
   * @return estimated friction coefficient {@code mu}
   */
  public double getEstimatedMu() {
    return gripEstimator.getEstimatedMu();
  }

  /**
   * Seeds the carpet friction estimate (for example, restoring a persisted value from {@code
   * Preferences} on robot boot).
   *
   * @param mu starting coefficient of friction to seed
   */
  public void setEstimatedMu(double mu) {
    gripEstimator.setEstimatedMu(mu);
  }

  /**
   * Resets the grip estimate and per-wheel traction trims back to the profile default. Call when
   * resetting learned carpet grip after wheel changes.
   */
  public void resetEstimatedMu() {
    gripEstimator.resetEstimatedMu();
  }

  /**
   * Finishes the current enabled driving session and returns the blended {@code mu} to persist
   * across matches, or {@link Double#NaN} if the robot drove too short a distance to update.
   *
   * @param previousSavedMu previously persisted {@code mu}, or {@link Double#NaN} if none
   * @return updated {@code mu} to persist, or {@link Double#NaN}
   */
  public double finishSessionAndComputePersistedMu(double previousSavedMu) {
    return gripEstimator.finishSessionAndComputePersistedMu(previousSavedMu);
  }

  /**
   * Returns the live estimated battery internal resistance in ohms.
   *
   * @return estimated internal resistance in ohms
   */
  public double getEstimatedBatteryResistanceOhm() {
    return batteryBudget.getEstimatedResistanceOhm();
  }

  /**
   * Returns the live total drivetrain supply-current budget in amps.
   *
   * @return allowed drivetrain supply current in amps
   */
  /**
   * Applies an external upper ceiling on the total drivetrain supply-current budget (such as from
   * {@link com.overture.lib.energy.EnergyBudget} thermal breaker protection). Pass {@link
   * Double#POSITIVE_INFINITY} to leave only {@link BatteryBudget} active.
   *
   * @param ceilingAmps upper ceiling on total drivetrain supply current, in amps
   */
  public void setExternalCurrentBudgetCeilingAmps(double ceilingAmps) {
    this.externalCurrentCeilingA =
        Double.isFinite(ceilingAmps) && ceilingAmps > 0.0 ? ceilingAmps : Double.POSITIVE_INFINITY;
  }

  /**
   * Returns the latest battery-sag drivetrain supply-current budget (without external thermal
   * clamping), in amps. Used by {@code EnergyBudget} as its fast sag input.
   *
   * @return battery-sag drivetrain supply-current budget, in amps
   */
  public double getBatterySagBudgetA() {
    return batteryBudget.getCurrentBudgetA();
  }

  /**
   * Returns the latest effective total drivetrain supply-current budget in amps after combining
   * battery sag and any external thermal breaker ceiling.
   *
   * @return active drivetrain supply-current budget in amps
   */
  public double getCurrentBudgetA() {
    return Math.min(batteryBudget.getCurrentBudgetA(), externalCurrentCeilingA);
  }

  /**
   * Returns the latest traction- and battery-feasible robot-relative chassis velocities.
   *
   * @return latest feasible chassis velocities
   */
  public ChassisSpeeds getCurrentSetpointSpeeds() {
    return currentSetpoint.chassisSpeeds;
  }

  /**
   * Returns the full latest {@link SwerveSetpoint} (chassis speeds, module targets, wheel forces,
   * and normal loads).
   *
   * @return latest swerve setpoint
   */
  public SwerveSetpoint getCurrentSetpoint() {
    return currentSetpoint;
  }

  /**
   * Returns the static braking-drag current cancellation {@code kS} in amps.
   *
   * @return braking drag {@code kS} in amps
   */
  public double getBrakeDragKSAmps() {
    return brakeDragKSAmps;
  }

  /**
   * Returns the viscous braking-drag current cancellation {@code kV} in amps per wheel rps.
   *
   * @return braking drag {@code kV} in A / (wheel rps)
   */
  public double getBrakeDragKVAmpsPerWheelRps() {
    return brakeDragKVAmpsPerWheelRps;
  }
}
