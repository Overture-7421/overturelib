// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/**
 * Production Phoenix 6 adapter for {@link SwerveModuleIO}, owning the two TalonFX motors, fused
 * CANcoder, status signal subscriptions, and reusable CTRE control requests for one corner.
 */
final class PhoenixSwerveModuleIO implements SwerveModuleIO {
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
  private final StatusSignal<Voltage> turnVoltageSignal;
  private final StatusSignal<Temperature> driveTempSignal;
  private final StatusSignal<Temperature> turnTempSignal;
  private final BaseStatusSignal[] odometrySignals;
  private final BaseStatusSignal[] inputSignals;

  private final PositionVoltage turnVoltage = new PositionVoltage(0);
  private final VelocityVoltage driveVelocityVoltage = new VelocityVoltage(0);
  private final VelocityTorqueCurrentFOC driveVelocityTorqueCurrent =
      new VelocityTorqueCurrentFOC(0);
  private final VoltageOut driveVoltageOut = new VoltageOut(0);
  private final VoltageOut turnVoltageOut = new VoltageOut(0);
  private final MotorOutputConfigs driveMotorOutput;
  private final MotorOutputConfigs turnMotorOutput;
  private final CurrentLimitsConfigs driveCurrentLimits;
  private final double nominalDriveSupplyLowerLimitA;

  /** Instantiates drive/turn TalonFX motors, fused CANcoder, and 200/100 Hz status signals. */
  PhoenixSwerveModuleIO(ResolvedModuleConfig config) {
    this.driveMotorOutput = copyMotorOutput(config.driveMotorConfigInternal().MotorOutput);
    this.turnMotorOutput = copyMotorOutput(config.turnMotorConfigInternal().MotorOutput);
    this.driveCurrentLimits = copyCurrentLimits(config.driveMotorConfigInternal().CurrentLimits);
    this.nominalDriveSupplyLowerLimitA = this.driveCurrentLimits.SupplyCurrentLowerLimit;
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
    this.turnVoltageSignal = turnMotor.getMotorVoltage(false);
    this.driveTempSignal = driveMotor.getDeviceTemp(false);
    this.turnTempSignal = turnMotor.getDeviceTemp(false);
    this.odometrySignals =
        new BaseStatusSignal[] {
          drivePositionSignal, driveVelocitySignal, turnAngleSignal, turnVelocitySignal
        };
    this.inputSignals = configureAndCollectSignals();
    BaseStatusSignal.refreshAll(inputSignals);
  }

  /** Sets Phoenix CAN update frequencies for all module signals and returns the batched array. */
  private BaseStatusSignal[] configureAndCollectSignals() {
    BaseStatusSignal.setUpdateFrequencyForAll(
        OdometrySampler.kDefaultRateHz,
        drivePositionSignal,
        driveVelocitySignal,
        turnAngleSignal,
        turnVelocitySignal);
    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0,
        driveStatorCurrentSignal,
        driveSupplyCurrentSignal,
        driveVoltageSignal,
        turnVoltageSignal,
        driveFeedForwardSignal);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, driveTempSignal, turnTempSignal);
    return new BaseStatusSignal[] {
      drivePositionSignal,
      driveVelocitySignal,
      driveVoltageSignal,
      turnVoltageSignal,
      driveFeedForwardSignal,
      driveStatorCurrentSignal,
      driveSupplyCurrentSignal,
      turnAngleSignal,
      turnVelocitySignal,
      driveTempSignal,
      turnTempSignal
    };
  }

  @Override
  public BaseStatusSignal[] getInputSignals() {
    return inputSignals;
  }

  @Override
  public BaseStatusSignal[] getOdometrySignals() {
    return odometrySignals;
  }

  @Override
  public void readOdometryRotations(double[] out) {
    out[0] =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
            drivePositionSignal, driveVelocitySignal);
    out[1] =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAngleSignal, turnVelocitySignal);
    if (out.length >= 4) {
      out[2] = driveVelocitySignal.getValueAsDouble();
      out[3] = turnVelocitySignal.getValueAsDouble();
    }
  }

  @Override
  public double getOdometryLatencySeconds() {
    return SampleTimeMath.averageLatencySeconds(
        drivePositionSignal.getTimestamp().getLatency(),
        turnAngleSignal.getTimestamp().getLatency());
  }

  @Override
  public void readInputs(Inputs out) {
    out.turnAngleRotations =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAngleSignal, turnVelocitySignal);
    out.turnVelocityRps = turnVelocitySignal.getValueAsDouble();
    out.drivePositionRotations =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
            drivePositionSignal, driveVelocitySignal);
    out.driveVelocityRps = driveVelocitySignal.getValueAsDouble();
    out.driveVoltageV = driveVoltageSignal.getValueAsDouble();
    out.turnVoltageV = turnVoltageSignal.getValueAsDouble();
    out.driveFeedForward = driveFeedForwardSignal.getValueAsDouble();
    out.driveStatorCurrentA = driveStatorCurrentSignal.getValueAsDouble();
    out.driveSupplyCurrentA = driveSupplyCurrentSignal.getValueAsDouble();
    out.driveTempC = readOptionalTempC(driveTempSignal);
    out.turnTempC = readOptionalTempC(turnTempSignal);
  }

  /** Returns device temperature in Celsius when the signal is OK and finite, else {@code NaN}. */
  private static double readOptionalTempC(StatusSignal<Temperature> signal) {
    if (!signal.getStatus().isOK()) {
      return Double.NaN;
    }
    double val = signal.getValueAsDouble();
    return Double.isFinite(val) ? val : Double.NaN;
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
  public void setTurnVoltage(double volts, boolean enableFoc) {
    driveMotor.setControl(driveVoltageOut.withOutput(0.0).withEnableFOC(false));
    turnMotor.setControl(turnVoltageOut.withOutput(volts).withEnableFOC(enableFoc));
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    NeutralModeValue mode = coast ? NeutralModeValue.Coast : NeutralModeValue.Brake;
    driveMotor.getConfigurator().apply(driveMotorOutput.withNeutralMode(mode), 0.05);
    turnMotor.getConfigurator().apply(turnMotorOutput.withNeutralMode(mode), 0.05);
  }

  @Override
  public void setDriveSupplyCurrentLimit(double amps) {
    if (!Double.isFinite(amps) || amps <= 0.0) {
      return;
    }
    double lower = Math.min(nominalDriveSupplyLowerLimitA, amps);
    driveMotor
        .getConfigurator()
        .apply(
            driveCurrentLimits
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLimit(amps)
                .withSupplyCurrentLowerLimit(lower),
            0.05);
  }

  /** Copies {@link CurrentLimitsConfigs} so dynamic supply throttling preserves stator limits. */
  private static CurrentLimitsConfigs copyCurrentLimits(CurrentLimitsConfigs src) {
    return new CurrentLimitsConfigs()
        .withStatorCurrentLimit(src.StatorCurrentLimit)
        .withStatorCurrentLimitEnable(src.StatorCurrentLimitEnable)
        .withSupplyCurrentLimit(src.SupplyCurrentLimit)
        .withSupplyCurrentLimitEnable(src.SupplyCurrentLimitEnable)
        .withSupplyCurrentLowerLimit(src.SupplyCurrentLowerLimit)
        .withSupplyCurrentLowerTime(src.SupplyCurrentLowerTime);
  }

  /** Copies a {@link MotorOutputConfigs} snapshot so neutral-mode updates preserve inversion. */
  private static MotorOutputConfigs copyMotorOutput(MotorOutputConfigs src) {
    return new MotorOutputConfigs()
        .withInverted(src.Inverted)
        .withNeutralMode(src.NeutralMode)
        .withDutyCycleNeutralDeadband(src.DutyCycleNeutralDeadband)
        .withPeakForwardDutyCycle(src.PeakForwardDutyCycle)
        .withPeakReverseDutyCycle(src.PeakReverseDutyCycle)
        .withControlTimesyncFreqHz(src.ControlTimesyncFreqHz);
  }

  @Override
  public void updateConnectionAlerts() {
    driveMotor.updateConnectionAlert();
    turnMotor.updateConnectionAlert();
    canCoder.updateConnectionAlert();
  }
}
