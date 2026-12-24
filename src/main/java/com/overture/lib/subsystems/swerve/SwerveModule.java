// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.DriveCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.TurnCommand;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * Pure-Java per-corner swerve actuator conditioner owned above {@link DrivetrainIO} by {@link
 * ChassisControlLoop}, applying azimuth optimization, anti-commutator lead, cubic cosine scaling,
 * turn deadband, standstill 0 V brake, bevel drive-steer output coupling, and FOC/voltage dispatch.
 *
 * <p>Because this module sits above {@link DrivetrainIO}, every swerve orchestration and high-rate
 * control-loop test exercises the exact same wheel conditioning that runs on physical hardware.
 */
final class SwerveModule {
  private static final double kIdleDriveSpeedMps = 0.03;
  private static final double kAntiCommutatorVelocityRps = 2.0;
  private static final double kAntiCommutatorMinErrorRad = Math.toRadians(60.0);
  private static final double kRadPerSecToRps = 1.0 / (2.0 * Math.PI);
  private static final TurnCommand kTurnZeroVolts = new TurnCommand.ZeroVolts();
  private static final DriveCommand kDriveIdleBrake = new DriveCommand.IdleBrake();

  /** Pure-Java conditioned actuator outputs testable without Phoenix hardware natives. */
  record ConditionedCommand(
      SwerveModuleState targetState,
      double azimuthVelocityRps,
      boolean holdTurnZeroVolts,
      boolean idleDriveAtRest,
      double signedScale,
      double effectiveFeedforwardAmps,
      double effectiveFeedforwardVolts,
      double effectiveFeedforwardAccelMps2) {}

  private final ResolvedModuleConfig config;
  private final double wheelCircumferenceMeters;
  private final boolean useTorqueCurrentControl;
  private final boolean hasDriveSlot0KA;

  private SwerveModuleState latestState = new SwerveModuleState();
  private double latestTurnVelocityRps;

  /** Constructs a swerve module conditioner from immutable resolved corner config. */
  SwerveModule(ResolvedModuleConfig config) {
    this.config = Objects.requireNonNull(config, "config");
    this.wheelCircumferenceMeters = Math.PI * config.wheelDiameterMeters();
    this.useTorqueCurrentControl = config.useTorqueCurrentControl();
    this.hasDriveSlot0KA = config.driveSlot0KA() > 0.0;
  }

  /** Creates all four corner conditioners from resolved chassis module configs. */
  static SwerveModule[] createAll(ResolvedModuleConfig[] configs) {
    SwerveModule[] modules = new SwerveModule[4];
    for (int i = 0; i < 4; i++) {
      modules[i] = new SwerveModule(configs[i]);
    }
    return modules;
  }

  /** Refreshes all four conditioners from a 50 Hz {@link DrivetrainIO.Inputs} snapshot. */
  static void updateAllFromInputs(SwerveModule[] modules, DrivetrainIO.Inputs inputs) {
    for (int i = 0; i < 4; i++) {
      modules[i].updateMeasuredState(
          inputs.moduleStates[i], inputs.turnVelocitiesRadPerSec[i] * kRadPerSecToRps);
    }
  }

  /** Refreshes all four conditioners from a high-rate {@link OdometrySample} when present. */
  static void updateAllFromSample(SwerveModule[] modules, OdometrySample sample) {
    SwerveModuleState[] states = sample.moduleStates();
    if (states == null) {
      return;
    }
    double[] turnRps = sample.turnVelocitiesRps();
    for (int i = 0; i < 4; i++) {
      double steerRps = (turnRps != null) ? turnRps[i] : Double.NaN;
      modules[i].updateMeasuredState(states[i], steerRps);
    }
  }

  /** Conditions all four closed-loop dynamics commands into a {@link DrivetrainCommand}. */
  static DrivetrainCommand resolveAllClosedLoop(
      SwerveModule[] modules,
      ModuleCommand[] cmds,
      boolean forceAngleAndBrake,
      ModuleActuatorCommand[] outActuators,
      SwerveModuleState[] outStates) {
    for (int i = 0; i < 4; i++) {
      outStates[i] = cmds[i].targetState();
      outActuators[i] = modules[i].resolveClosedLoop(cmds[i], forceAngleAndBrake);
    }
    return new DrivetrainCommand(outActuators);
  }

  /** Resolves open-loop drive SysId straight-ahead voltage commands for all four corners. */
  static DrivetrainCommand resolveAllDriveSysId(
      SwerveModule[] modules, double volts, ModuleActuatorCommand[] outActuators) {
    for (int i = 0; i < 4; i++) {
      outActuators[i] = modules[i].resolveDriveSysId(volts);
    }
    return new DrivetrainCommand(outActuators);
  }

  /** Resolves open-loop steer SysId voltage commands for all four corners. */
  static DrivetrainCommand resolveAllTurnSysId(
      SwerveModule[] modules, double volts, ModuleActuatorCommand[] outActuators) {
    for (int i = 0; i < 4; i++) {
      outActuators[i] = modules[i].resolveTurnSysId(volts);
    }
    return new DrivetrainCommand(outActuators);
  }

  /**
   * Optimizes azimuth angle, applies cubic cosine velocity scaling, detects idle turn deadband and
   * standstill 0 V drive brake, and scales feedforward signs when azimuth flips by 180 degrees.
   */
  static ConditionedCommand conditionCommand(
      ModuleCommand command,
      SwerveModuleState measuredState,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    return conditionCommand(command, measuredState, 0.0, turnDeadbandDegrees, forceAngle);
  }

  /**
   * Optimizes azimuth angle with spin-opposing anti-commutator lead (preventing high-speed steer
   * overshoot past +/-90 deg from latching into a runaway 180-deg flip cycle), applies cubic cosine
   * velocity scaling against true wheel alignment, and resolves idle deadband and feedforward sign.
   */
  static ConditionedCommand conditionCommand(
      ModuleCommand command,
      SwerveModuleState measuredState,
      double measuredTurnVelocityRps,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    SwerveModuleState cmd =
        new SwerveModuleState(
            command.targetState().speedMetersPerSecond, command.targetState().angle);
    cmd.optimize(measuredState.angle);
    cmd = guardAgainstCommutatorSpin(cmd, measuredState.angle, measuredTurnVelocityRps);
    double cosErr = Math.max(0.0, cmd.angle.minus(measuredState.angle).getCos());
    double cosScale = cosErr * cosErr * cosErr;
    cmd.speedMetersPerSecond *= cosScale;

    boolean flipped = wasAngleFlipped(command.targetState().angle, cmd.angle);
    double signedScale = (flipped ? -1.0 : 1.0) * cosScale;

    double azimuthVelRps = command.azimuthVelocityRadPerSec() * kRadPerSecToRps;
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(measuredState.angle).getDegrees());
    boolean holdTurnZeroVolts =
        !forceAngle
            && azimuthErrorDeg <= turnDeadbandDegrees
            && Math.abs(cmd.speedMetersPerSecond) < 0.05
            && Math.abs(azimuthVelRps) < 0.02;

    double effFfAmps = signedScale * command.feedforwardStatorAmps();
    boolean idleDriveAtRest =
        Math.abs(cmd.speedMetersPerSecond) < kIdleDriveSpeedMps
            && Math.abs(measuredState.speedMetersPerSecond) < 0.06
            && Math.abs(effFfAmps) < 2.0;

    return new ConditionedCommand(
        cmd,
        azimuthVelRps,
        holdTurnZeroVolts,
        idleDriveAtRest,
        signedScale,
        effFfAmps,
        signedScale * command.feedforwardVolts(),
        signedScale * command.wheelAccelMps2());
  }

  /**
   * Prevents a rapidly spinning wheel that overshoots +/-90 deg from flipping into the pole ahead
   * in its spin direction (which would commutate the steer motor into a sustained runaway spin).
   */
  private static SwerveModuleState guardAgainstCommutatorSpin(
      SwerveModuleState optimized, Rotation2d measuredAngle, double measuredTurnVelocityRps) {
    if (!Double.isFinite(measuredTurnVelocityRps)
        || Math.abs(measuredTurnVelocityRps) < kAntiCommutatorVelocityRps) {
      return optimized;
    }
    double errRad = optimized.angle.minus(measuredAngle).getRadians();
    if (Math.abs(errRad) > kAntiCommutatorMinErrorRad && errRad * measuredTurnVelocityRps > 0.0) {
      return new SwerveModuleState(
          -optimized.speedMetersPerSecond, optimized.angle.rotateBy(Rotation2d.k180deg));
    }
    return optimized;
  }

  /** Returns whether azimuth optimization reversed the wheel direction by more than 90 degrees. */
  static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  /**
   * Updates cached measured velocity, azimuth angle, and steer angular velocity used by subsequent
   * closed-loop command conditioning.
   *
   * @param measuredState fresh uncoupled module velocity and steer angle
   * @param turnVelocityRps measured steer azimuth angular velocity in RPS (non-finite preserves
   *     previous value)
   */
  void updateMeasuredState(SwerveModuleState measuredState, double turnVelocityRps) {
    if (measuredState != null && measuredState.angle != null) {
      latestState = new SwerveModuleState(measuredState.speedMetersPerSecond, measuredState.angle);
    }
    if (Double.isFinite(turnVelocityRps)) {
      latestTurnVelocityRps = turnVelocityRps;
    }
  }

  /** Conditions one closed-loop {@link ModuleCommand} into a hardware actuator command. */
  ModuleActuatorCommand resolveClosedLoop(ModuleCommand command, boolean forceAngleAndBrake) {
    ConditionedCommand cond =
        conditionCommand(
            command,
            latestState,
            latestTurnVelocityRps,
            config.turnDeadbandDegrees(),
            forceAngleAndBrake);
    TurnCommand turn =
        cond.holdTurnZeroVolts()
            ? kTurnZeroVolts
            : new TurnCommand.Position(
                cond.targetState().angle.getRotations(),
                cond.azimuthVelocityRps(),
                config.useFOCTurn());
    DriveCommand drive = resolveDriveCommand(cond, forceAngleAndBrake);
    return new ModuleActuatorCommand(turn, drive);
  }

  /** Selects standstill brake, TorqueCurrentFOC, or VoltageVelocity drive actuator command. */
  private DriveCommand resolveDriveCommand(ConditionedCommand cond, boolean forceAngleAndBrake) {
    double targetWheelRps = cond.targetState().speedMetersPerSecond / wheelCircumferenceMeters;
    double coupledWheelRps =
        DriveSteerCouplingMath.coupledWheelRps(
            targetWheelRps,
            latestTurnVelocityRps,
            config.couplingGearRatio(),
            config.driveGearRatio());
    if (cond.idleDriveAtRest()
        && Math.abs(coupledWheelRps * wheelCircumferenceMeters) < kIdleDriveSpeedMps) {
      return kDriveIdleBrake;
    }
    if (useTorqueCurrentControl) {
      return new DriveCommand.VelocityTorqueCurrent(
          coupledWheelRps, cond.effectiveFeedforwardAmps());
    }
    double wheelAccelRps2 =
        hasDriveSlot0KA ? cond.effectiveFeedforwardAccelMps2() / wheelCircumferenceMeters : 0.0;
    return new DriveCommand.VelocityVoltage(
        coupledWheelRps,
        wheelAccelRps2,
        cond.effectiveFeedforwardVolts(),
        config.useFOCDrive(),
        forceAngleAndBrake);
  }

  /** Resolves open-loop drive SysId command holding azimuth straight forward at 0 deg. */
  ModuleActuatorCommand resolveDriveSysId(double volts) {
    return new ModuleActuatorCommand(
        new TurnCommand.Position(0.0, 0.0, config.useFOCTurn()),
        new DriveCommand.OpenLoopVoltage(volts, config.useFOCDrive()));
  }

  /** Resolves open-loop steer SysId command holding drive output at 0 V. */
  ModuleActuatorCommand resolveTurnSysId(double volts) {
    return new ModuleActuatorCommand(
        new TurnCommand.OpenLoopVoltage(volts, config.useFOCTurn()),
        new DriveCommand.OpenLoopVoltage(0.0, false));
  }

  /** Returns {@code true} when closed-loop drive control uses 1 kHz TorqueCurrentFOC. */
  boolean usesTorqueCurrentControl() {
    return useTorqueCurrentControl;
  }
}
