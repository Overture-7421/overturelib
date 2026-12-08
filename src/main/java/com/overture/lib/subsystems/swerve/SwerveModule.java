// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * A single swerve module translating between physical robot/wheel units and {@link SwerveModuleIO},
 * applying azimuth optimization, cubic cosine scaling, turn deadband, standstill 0 V brake, and
 * FOC/voltage mode selection.
 *
 * <p>Owned by {@link PhoenixDrivetrainIO} behind the {@link DrivetrainIO} seam. All device configs
 * are resolved once in {@link SwerveChassisConfig} and hardware calls go through {@link
 * SwerveModuleIO}.
 */
final class SwerveModule {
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
  private final SwerveModuleIO io;
  private final SwerveModuleIO.Inputs inputs = new SwerveModuleIO.Inputs();
  private final double wheelCircumferenceMeters;
  private final boolean useTorqueCurrentControl;
  private final boolean hasDriveSlot0KA;

  private final SwerveModuleState latestState = new SwerveModuleState();
  private final SwerveModulePosition latestPosition = new SwerveModulePosition();

  SwerveModule(ResolvedModuleConfig config) {
    this(config, new PhoenixSwerveModuleIO(Objects.requireNonNull(config, "config")));
  }

  SwerveModule(ResolvedModuleConfig config, SwerveModuleIO io) {
    this.config = Objects.requireNonNull(config, "config");
    this.io = Objects.requireNonNull(io, "io");
    this.wheelCircumferenceMeters = Math.PI * config.wheelDiameterMeters();
    this.useTorqueCurrentControl = config.useTorqueCurrentControl();
    this.hasDriveSlot0KA = config.driveMotorConfigInternal().Slot0.kA > 0.0;

    readInputs();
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
    SwerveModuleState cmd =
        new SwerveModuleState(
            command.targetState().speedMetersPerSecond, command.targetState().angle);
    cmd.optimize(measuredState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(measuredState.angle).getCos());
    double cosScale = cosErr * cosErr * cosErr;
    cmd.speedMetersPerSecond *= cosScale;

    boolean flipped = wasAngleFlipped(command.targetState().angle, cmd.angle);
    double signedScale = (flipped ? -1.0 : 1.0) * cosScale;

    double azimuthVelRps = command.azimuthVelocityRadPerSec() / (2.0 * Math.PI);
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(measuredState.angle).getDegrees());
    boolean holdTurnZeroVolts =
        !forceAngle
            && azimuthErrorDeg <= turnDeadbandDegrees
            && Math.abs(cmd.speedMetersPerSecond) < 0.05
            && Math.abs(azimuthVelRps) < 0.02;

    double effFfAmps = signedScale * command.feedforwardStatorAmps();
    boolean idleDriveAtRest =
        Math.abs(cmd.speedMetersPerSecond) < 0.03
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

  static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  void setCommand(ModuleCommand command, boolean forceAngleAndBrake) {
    ConditionedCommand cond =
        conditionCommand(command, latestState, config.turnDeadbandDegrees(), forceAngleAndBrake);

    if (cond.holdTurnZeroVolts()) {
      io.setTurnZeroVolts();
    } else {
      io.setTurnPosition(
          cond.targetState().angle.getRotations(), cond.azimuthVelocityRps(), config.useFOCTurn());
    }

    if (cond.idleDriveAtRest()) {
      io.setDriveIdleBrake();
      return;
    }

    double wheelRps = cond.targetState().speedMetersPerSecond / wheelCircumferenceMeters;
    if (useTorqueCurrentControl) {
      io.setDriveVelocityTorqueCurrent(wheelRps, cond.effectiveFeedforwardAmps());
    } else {
      double wheelAccelRps2 =
          hasDriveSlot0KA ? cond.effectiveFeedforwardAccelMps2() / wheelCircumferenceMeters : 0.0;
      io.setDriveVelocityVoltage(
          wheelRps,
          wheelAccelRps2,
          cond.effectiveFeedforwardVolts(),
          config.useFOCDrive(),
          forceAngleAndBrake);
    }
  }

  void setVoltageDriveStraight(double volts) {
    io.setTurnPosition(0.0, 0.0, config.useFOCTurn());
    io.setDriveVoltage(volts, config.useFOCDrive());
  }

  BaseStatusSignal[] getInputSignals() {
    return io.getInputSignals();
  }

  CANBus getCanBus() {
    return config.canBus();
  }

  String getName() {
    return config.moduleName();
  }

  boolean usesTorqueCurrentControl() {
    return useTorqueCurrentControl;
  }

  void readInputs() {
    io.readInputs(inputs);
    Rotation2d angle = Rotation2d.fromRotations(inputs.turnAngleRotations);
    latestState.speedMetersPerSecond = inputs.driveVelocityRps * wheelCircumferenceMeters;
    latestState.angle = angle;
    latestPosition.distanceMeters = inputs.drivePositionRotations * wheelCircumferenceMeters;
    latestPosition.angle = angle;
  }

  void copyPositionInto(SwerveModulePosition out) {
    out.distanceMeters = latestPosition.distanceMeters;
    out.angle = latestPosition.angle;
  }

  void copyStateInto(SwerveModuleState out) {
    out.speedMetersPerSecond = latestState.speedMetersPerSecond;
    out.angle = latestState.angle;
  }

  double getVoltageDrive() {
    return inputs.driveVoltageV;
  }

  double getClosedLoopFeedForward() {
    return inputs.driveFeedForward;
  }

  double getDriveStatorCurrentAmps() {
    return inputs.driveStatorCurrentA;
  }

  double getDriveSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentA;
  }

  void updateConnectionAlerts() {
    io.updateConnectionAlerts();
  }
}
