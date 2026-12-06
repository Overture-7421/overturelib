// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/**
 * Production Phoenix 6 adapter for {@link SwerveModuleIO}, owning the two TalonFX motors, fused
 * CANcoder, status signal subscriptions, and reusable CTRE control requests for one corner.
 */
final class PhoenixSwerveModuleIO implements SwerveModuleIO {
  private final OverTalonFX driveMotor;
  private final OverTalonFX turnMotor;
  private final OverCANCoder canCoder;

  // Batched sensor signals (refreshed once per loop by PhoenixDrivetrainIO).
  private final StatusSignal<Angle> drivePositionSignal;
  private final StatusSignal<AngularVelocity> driveVelocitySignal;
  private final StatusSignal<Voltage> driveVoltageSignal;
  private final StatusSignal<Double> driveFeedForwardSignal;
  private final StatusSignal<Current> driveStatorCurrentSignal;
  private final StatusSignal<Current> driveSupplyCurrentSignal;
  private final StatusSignal<Angle> turnAngleSignal;
  private final StatusSignal<AngularVelocity> turnVelocitySignal;
  private final BaseStatusSignal[] inputSignals;

  private final PositionVoltage turnVoltage = new PositionVoltage(0);
  private final VelocityVoltage driveVelocityVoltage = new VelocityVoltage(0);
  private final VelocityTorqueCurrentFOC driveVelocityTorqueCurrent =
      new VelocityTorqueCurrentFOC(0);
  private final VoltageOut driveVoltageOut = new VoltageOut(0);
  private final VoltageOut turnVoltageOut = new VoltageOut(0);

  PhoenixSwerveModuleIO(SwerveModuleConfig config) {
    config.TurnMotorConfig.ClosedLoopGeneral.withContinuousWrap(true);
    config.TurnMotorConfig.Feedback.withFeedbackRemoteSensorID(config.EncoderConfig.CanCoderId)
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withRotorToSensorRatio(config.TurnGearRatio);
    config.DriveMotorConfig.Feedback.withSensorToMechanismRatio(config.DriveGearRatio);

    this.driveMotor = new OverTalonFX(config.DriveMotorConfig, config.driveMotorId, config.CanBus);
    this.turnMotor = new OverTalonFX(config.TurnMotorConfig, config.turnMotorId, config.CanBus);
    this.canCoder = new OverCANCoder(config.EncoderConfig, config.CanBus);

    turnMotor.setControl(turnVoltage.withPosition(0).withEnableFOC(config.useFOCTurn));
    driveMotor.setPosition(0);

    drivePositionSignal = driveMotor.getPosition(false);
    driveVelocitySignal = driveMotor.getVelocity(false);
    driveVoltageSignal = driveMotor.getMotorVoltage(false);
    driveFeedForwardSignal = driveMotor.getClosedLoopFeedForward(false);
    driveStatorCurrentSignal = driveMotor.getTorqueCurrent(false);
    driveSupplyCurrentSignal = driveMotor.getSupplyCurrent(false);
    turnAngleSignal = canCoder.getAbsolutePosition(false);
    turnVelocitySignal = canCoder.getVelocity(false);

    // High-rate odometry and control signals on the signals actually read.
    BaseStatusSignal.setUpdateFrequencyForAll(
        200.0, drivePositionSignal, driveVelocitySignal, turnAngleSignal, turnVelocitySignal);
    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0, driveStatorCurrentSignal, driveSupplyCurrentSignal, driveVoltageSignal);
    driveFeedForwardSignal.setUpdateFrequency(50.0);

    inputSignals =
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
  }

  @Override
  public BaseStatusSignal[] getInputSignals() {
    return inputSignals;
  }

  @Override
  public void readInputs(Inputs out) {
    out.turnAngleRotations =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAngleSignal, turnVelocitySignal);
    out.drivePositionRotations =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
            drivePositionSignal, driveVelocitySignal);
    out.driveVelocityRps = driveVelocitySignal.getValueAsDouble();
    out.driveVoltageV = driveVoltageSignal.getValueAsDouble();
    out.driveFeedForward = driveFeedForwardSignal.getValueAsDouble();
    out.driveStatorCurrentA = driveStatorCurrentSignal.getValueAsDouble();
    out.driveSupplyCurrentA = driveSupplyCurrentSignal.getValueAsDouble();
  }

  @Override
  public void setTurnZeroVolts() {
    turnMotor.setControl(turnVoltageOut.withOutput(0.0));
  }

  @Override
  public void setTurnPosition(double targetRotations, double velocityRps, boolean enableFoc) {
    turnMotor.setControl(
        turnVoltage
            .withPosition(targetRotations)
            .withVelocity(velocityRps)
            .withEnableFOC(enableFoc)
            .withSlot(0));
  }

  @Override
  public void setDriveIdleBrake() {
    driveMotor.setControl(driveVoltageOut.withOutput(0.0).withOverrideBrakeDurNeutral(true));
  }

  @Override
  public void setDriveVelocityTorqueCurrent(double wheelRps, double feedForwardAmps) {
    driveMotor.setControl(
        driveVelocityTorqueCurrent
            .withVelocity(wheelRps)
            .withFeedForward(feedForwardAmps)
            .withOverrideCoastDurNeutral(false)
            .withSlot(1));
  }

  @Override
  public void setDriveVelocityVoltage(
      double wheelRps,
      double wheelAccelRps2,
      double feedForwardVolts,
      boolean enableFoc,
      boolean brakeOverride) {
    driveMotor.setControl(
        driveVelocityVoltage
            .withVelocity(wheelRps)
            .withAcceleration(wheelAccelRps2)
            .withFeedForward(feedForwardVolts)
            .withEnableFOC(enableFoc)
            .withOverrideBrakeDurNeutral(brakeOverride)
            .withSlot(0));
  }

  @Override
  public void setDriveVoltage(double volts, boolean enableFoc) {
    driveMotor.setControl(driveVoltageOut.withOutput(volts).withEnableFOC(enableFoc));
  }

  @Override
  public void updateConnectionAlerts() {
    driveMotor.updateConnectionAlert();
    turnMotor.updateConnectionAlert();
    canCoder.updateConnectionAlert();
  }
}
