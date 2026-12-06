// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import java.util.Objects;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * A single swerve module: one drive motor, one turn motor, and one absolute encoder.
 *
 * <p>Owned by {@link PhoenixDrivetrainIO} behind the {@link DrivetrainIO} seam. All device configs
 * are resolved once in {@link SwerveChassisConfig} and all sensors are refreshed in one batched CAN
 * call per bus.
 */
final class SwerveModule {
  /** Pure-Java conditioned actuator outputs testable without Phoenix hardware natives. */
  record ConditionedCommand(
      SwerveModuleVelocity targetState,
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

  private final OverTalonFX driveMotor;
  private final OverTalonFX turnMotor;
  private final OverCANCoder canCoder;

  private final StatusSignal<Angle> drivePositionSignal;
  private final StatusSignal<AngularVelocity> driveVelocitySignal;
  private final StatusSignal<Voltage> driveVoltageSignal;
  private final StatusSignal<Double> driveFeedForwardSignal;
  private final StatusSignal<Current> driveStatorCurrentSignal;
  private final StatusSignal<Current> driveSupplyCurrentSignal;
  private final StatusSignal<Angle> turnAngleSignal;
  private final StatusSignal<AngularVelocity> turnVelocitySignal;
  private final BaseStatusSignal[] inputSignals;

  private final SwerveModuleVelocity latestState = new SwerveModuleVelocity();
  private final SwerveModulePosition latestPosition = new SwerveModulePosition();

  private final PositionVoltage turnVoltage = new PositionVoltage(0);
  private final VelocityVoltage driveVelocityVoltage = new VelocityVoltage(0);
  private final VelocityTorqueCurrentFOC driveVelocityTorqueCurrent =
      new VelocityTorqueCurrentFOC(0);
  private final VoltageOut driveVoltageOut = new VoltageOut(0);
  private final VoltageOut turnVoltageOut = new VoltageOut(0);

  SwerveModule(ResolvedModuleConfig config) {
    this.config = Objects.requireNonNull(config, "config");
    this.wheelCircumferenceMeters = Math.PI * config.wheelDiameterMeters();
    this.useTorqueCurrentControl = config.useTorqueCurrentControl();
    this.hasDriveSlot0KA = config.driveMotorConfigInternal().Slot0.kA > 0.0;

    this.driveMotor =
        new OverTalonFX(config.driveMotorConfigInternal(), config.driveMotorId(), config.canBus());
    this.turnMotor =
        new OverTalonFX(config.turnMotorConfigInternal(), config.turnMotorId(), config.canBus());
    this.canCoder = new OverCANCoder(config.encoderConfigInternal(), config.canBus());

    turnMotor.setControl(turnVoltage.withPosition(0).withEnableFOC(config.useFOCTurn()));
    driveMotor.setPosition(0);

    this.drivePositionSignal = driveMotor.getPosition(false);
    this.driveVelocitySignal = driveMotor.getVelocity(false);
    this.driveVoltageSignal = driveMotor.getMotorVoltage(false);
    this.driveFeedForwardSignal = driveMotor.getClosedLoopFeedForward(false);
    this.driveStatorCurrentSignal = driveMotor.getStatorCurrent(false);
    this.driveSupplyCurrentSignal = driveMotor.getSupplyCurrent(false);
    this.turnAngleSignal = turnMotor.getPosition(false);
    this.turnVelocitySignal = turnMotor.getVelocity(false);

    BaseStatusSignal.setUpdateFrequencyForAll(
        200.0, drivePositionSignal, driveVelocitySignal, turnAngleSignal, turnVelocitySignal);
    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0,
        driveStatorCurrentSignal,
        driveSupplyCurrentSignal,
        driveVoltageSignal,
        driveFeedForwardSignal);

    this.inputSignals =
        new BaseStatusSignal[] {
          drivePositionSignal,
          driveVelocitySignal,
          driveVoltageSignal,
          driveFeedForwardSignal,
          driveStatorCurrentSignal,
          driveSupplyCurrentSignal,
          turnAngleSignal,
          turnVelocitySignal
        };

    BaseStatusSignal.refreshAll(inputSignals);
    readInputs();
  }

  static ConditionedCommand conditionCommand(
      ModuleCommand command,
      SwerveModuleVelocity measuredState,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    SwerveModuleVelocity cmd =
        new SwerveModuleVelocity(command.targetState().velocity, command.targetState().angle);
    cmd = cmd.optimize(measuredState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(measuredState.angle).getCos());
    double cosScale = cosErr * cosErr * cosErr;
    cmd.velocity *= cosScale;

    boolean flipped = wasAngleFlipped(command.targetState().angle, cmd.angle);
    double signedScale = (flipped ? -1.0 : 1.0) * cosScale;

    double azimuthVelRps = command.azimuthVelocityRadPerSec() / (2.0 * Math.PI);
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(measuredState.angle).getDegrees());
    boolean holdTurnZeroVolts =
        !forceAngle
            && azimuthErrorDeg <= turnDeadbandDegrees
            && Math.abs(cmd.velocity) < 0.05
            && Math.abs(azimuthVelRps) < 0.02;

    double effFfAmps = signedScale * command.feedforwardStatorAmps();
    boolean idleDriveAtRest =
        Math.abs(cmd.velocity) < 0.03
            && Math.abs(measuredState.velocity) < 0.06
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
      turnMotor.setControl(turnVoltageOut.withOutput(0.0));
    } else {
      turnMotor.setControl(
          turnVoltage
              .withPosition(cond.targetState().angle.getRotations())
              .withVelocity(cond.azimuthVelocityRps())
              .withEnableFOC(config.useFOCTurn())
              .withSlot(0));
    }

    if (cond.idleDriveAtRest()) {
      driveMotor.setControl(driveVoltageOut.withOutput(0.0).withOverrideBrakeDurNeutral(true));
      return;
    }

    double wheelRps = cond.targetState().velocity / wheelCircumferenceMeters;
    if (useTorqueCurrentControl) {
      driveMotor.setControl(
          driveVelocityTorqueCurrent
              .withVelocity(wheelRps)
              .withFeedForward(cond.effectiveFeedforwardAmps())
              .withOverrideCoastDurNeutral(false)
              .withSlot(1));
    } else {
      double wheelAccelRps2 =
          hasDriveSlot0KA ? cond.effectiveFeedforwardAccelMps2() / wheelCircumferenceMeters : 0.0;
      driveMotor.setControl(
          driveVelocityVoltage
              .withVelocity(wheelRps)
              .withAcceleration(wheelAccelRps2)
              .withFeedForward(cond.effectiveFeedforwardVolts())
              .withEnableFOC(config.useFOCDrive())
              .withOverrideBrakeDurNeutral(forceAngleAndBrake)
              .withSlot(0));
    }
  }

  void setVoltageDriveStraight(double volts) {
    turnMotor.setControl(
        turnVoltage.withPosition(0.0).withEnableFOC(config.useFOCTurn()).withSlot(0));
    driveMotor.setControl(driveVoltageOut.withOutput(volts).withEnableFOC(config.useFOCDrive()));
  }

  BaseStatusSignal[] getInputSignals() {
    return inputSignals;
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
    double compensatedTurnRot =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAngleSignal, turnVelocitySignal);
    double compensatedDriveRot =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
            drivePositionSignal, driveVelocitySignal);
    Rotation2d angle = Rotation2d.fromRotations(compensatedTurnRot);
    latestState.velocity = driveVelocitySignal.getValueAsDouble() * wheelCircumferenceMeters;
    latestState.angle = angle;
    latestPosition.distance = compensatedDriveRot * wheelCircumferenceMeters;
    latestPosition.angle = angle;
  }

  void copyPositionInto(SwerveModulePosition out) {
    out.distance = latestPosition.distance;
    out.angle = latestPosition.angle;
  }

  void copyStateInto(SwerveModuleVelocity out) {
    out.velocity = latestState.velocity;
    out.angle = latestState.angle;
  }

  double getVoltageDrive() {
    return driveVoltageSignal.getValueAsDouble();
  }

  double getClosedLoopFeedForward() {
    return driveFeedForwardSignal.getValueAsDouble();
  }

  double getDriveStatorCurrentAmps() {
    return driveStatorCurrentSignal.getValueAsDouble();
  }

  double getDriveSupplyCurrentAmps() {
    return driveSupplyCurrentSignal.getValueAsDouble();
  }

  void updateConnectionAlerts() {
    driveMotor.updateConnectionAlert();
    turnMotor.updateConnectionAlert();
    canCoder.updateConnectionAlert();
  }
}
