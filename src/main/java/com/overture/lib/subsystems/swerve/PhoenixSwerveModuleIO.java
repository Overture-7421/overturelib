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
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.overture.lib.energy.MechanismCurrentLimiter;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.PhoenixCustomizers;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.utils.PhoenixUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Production Phoenix 6 adapter for {@link SwerveModuleIO}, owning the two TalonFX motors, fused
 * CANcoder, status signal subscriptions, and reusable CTRE control requests for one corner.
 */
final class PhoenixSwerveModuleIO implements SwerveModuleIO {
  private static final double kKrakenX44FreeSpeedThresholdRadPerSec = 700.0;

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
  PhoenixSwerveModuleIO(
      ResolvedModuleConfig config,
      PhoenixCustomizers customizers,
      DCMotor driveMotorModel,
      DCMotor turnMotorModel) {
    var driveCfg = PhoenixSwerveConfigTranslator.buildDriveConfig(config, customizers);
    var turnCfg = PhoenixSwerveConfigTranslator.buildTurnConfig(config, customizers);
    var encoderCfg = PhoenixSwerveConfigTranslator.buildEncoderConfig(config, customizers);
    this.driveMotorOutput = copyMotorOutput(driveCfg.MotorOutput);
    this.turnMotorOutput = copyMotorOutput(turnCfg.MotorOutput);
    this.driveCurrentLimits = copyCurrentLimits(driveCfg.CurrentLimits);
    this.nominalDriveSupplyLowerLimitA = this.driveCurrentLimits.SupplyCurrentLowerLimit;
    this.driveMotor = new OverTalonFX(driveCfg, config.driveMotorId(), config.canBus());
    this.turnMotor = new OverTalonFX(turnCfg, config.turnMotorId(), config.canBus());
    this.canCoder = new OverCANCoder(encoderCfg, config.canBus());
    if (RobotBase.isSimulation()) {
      driveMotor.getSimState().setMotorType(resolveSimMotorType(driveMotorModel));
      turnMotor.getSimState().setMotorType(resolveSimMotorType(turnMotorModel));
    }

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

  /** Sets Phoenix CAN update frequencies, optimizes unused signals, and returns batched array. */
  private BaseStatusSignal[] configureAndCollectSignals() {
    BaseStatusSignal.setUpdateFrequencyForAll(
        OdometrySampler.kDefaultRateHz,
        drivePositionSignal,
        driveVelocitySignal,
        turnAngleSignal,
        turnVelocitySignal,
        canCoder.getPosition(false),
        canCoder.getVelocity(false));
    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0,
        driveStatorCurrentSignal,
        driveSupplyCurrentSignal,
        driveVoltageSignal,
        turnVoltageSignal,
        driveFeedForwardSignal);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, driveTempSignal, turnTempSignal);
    PhoenixUtil.tryUntilOK(
        PhoenixUtil.kDefaultBootAttempts,
        () -> ParentDevice.optimizeBusUtilizationForAll(driveMotor, turnMotor, canCoder));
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

  /** Returns all batched Phoenix status signals owned by this corner. */
  BaseStatusSignal[] getInputSignals() {
    return inputSignals;
  }

  /** Returns high-rate odometry Phoenix status signals owned by this corner. */
  BaseStatusSignal[] getOdometrySignals() {
    return odometrySignals;
  }

  /**
   * Reads cached latency-compensated raw drive/steer rotations and velocities into {@code out}
   * without allocating.
   *
   * @param out 4-element scratch buffer receiving {@code [driveRot, turnRot, driveRps, turnRps]}
   */
  void readOdometryRotations(double[] out) {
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

  /** Returns average timestamp latency of this corner's odometry signals, in seconds. */
  double getOdometryLatencySeconds() {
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
  public void applyCommand(ModuleActuatorCommand command) {
    applyTurnCommand(command.turn());
    applyDriveCommand(command.drive());
  }

  /** Applies the resolved steer actuator command to the turn TalonFX. */
  private void applyTurnCommand(TurnCommand turn) {
    if (turn instanceof TurnCommand.ZeroVolts) {
      turnMotor.setControl(turnVoltageOut.withOutput(0.0));
    } else if (turn instanceof TurnCommand.Position pos) {
      turnMotor.setControl(
          turnVoltage
              .withPosition(pos.targetRotations())
              .withVelocity(pos.velocityRps())
              .withEnableFOC(pos.enableFoc())
              .withSlot(0));
    } else if (turn instanceof TurnCommand.OpenLoopVoltage v) {
      turnMotor.setControl(turnVoltageOut.withOutput(v.volts()).withEnableFOC(v.enableFoc()));
    }
  }

  /** Applies the resolved drive actuator command to the drive TalonFX. */
  private void applyDriveCommand(DriveCommand drive) {
    if (drive instanceof DriveCommand.IdleBrake) {
      driveMotor.setControl(driveVoltageOut.withOutput(0.0).withOverrideBrakeDurNeutral(true));
    } else if (drive instanceof DriveCommand.VelocityTorqueCurrent tc) {
      driveMotor.setControl(
          driveVelocityTorqueCurrent
              .withVelocity(tc.wheelRps())
              .withFeedForward(tc.feedForwardAmps())
              .withOverrideCoastDurNeutral(false)
              .withSlot(1));
    } else if (drive instanceof DriveCommand.VelocityVoltage vv) {
      driveMotor.setControl(
          driveVelocityVoltage
              .withVelocity(vv.wheelRps())
              .withAcceleration(vv.wheelAccelRps2())
              .withFeedForward(vv.feedForwardVolts())
              .withEnableFOC(vv.enableFoc())
              .withOverrideBrakeDurNeutral(vv.brakeOverride())
              .withSlot(0));
    } else if (drive instanceof DriveCommand.OpenLoopVoltage v) {
      driveMotor.setControl(driveVoltageOut.withOutput(v.volts()).withEnableFOC(v.enableFoc()));
    }
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    if (driveMotorOutput.NeutralMode != NeutralModeValue.Coast) {
      NeutralModeValue driveMode = coast ? NeutralModeValue.Coast : driveMotorOutput.NeutralMode;
      MotorOutputConfigs nextDrive = copyMotorOutput(driveMotorOutput).withNeutralMode(driveMode);
      PhoenixUtil.applyRuntimeConfig(
          () -> driveMotor.getConfigurator().apply(nextDrive, 0.05),
          "Swerve drive motor " + driveMotor.getDeviceID());
    }
    if (turnMotorOutput.NeutralMode != NeutralModeValue.Coast) {
      NeutralModeValue turnMode = coast ? NeutralModeValue.Coast : turnMotorOutput.NeutralMode;
      MotorOutputConfigs nextTurn = copyMotorOutput(turnMotorOutput).withNeutralMode(turnMode);
      PhoenixUtil.applyRuntimeConfig(
          () -> turnMotor.getConfigurator().apply(nextTurn, 0.05),
          "Swerve turn motor " + turnMotor.getDeviceID());
    }
  }

  @Override
  public void setDriveSupplyCurrentLimit(double amps) {
    if (!Double.isFinite(amps) || amps <= 0.0) {
      return;
    }
    CurrentLimitsConfigs next =
        MechanismCurrentLimiter.buildUpdatedLimits(driveCurrentLimits, amps);
    next.SupplyCurrentLowerLimit = Math.min(nominalDriveSupplyLowerLimitA, amps);
    PhoenixUtil.applyRuntimeConfig(
        () -> driveMotor.getConfigurator().apply(next, 0.05),
        "Swerve drive motor " + driveMotor.getDeviceID());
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

  /** Maps a WPILib {@link DCMotor} to CTRE's {@link TalonFXSimState.MotorType} for sim back-EMF. */
  private static TalonFXSimState.MotorType resolveSimMotorType(DCMotor motor) {
    return motor != null && motor.freeSpeedRadPerSec > kKrakenX44FreeSpeedThresholdRadPerSec
        ? TalonFXSimState.MotorType.KrakenX44
        : TalonFXSimState.MotorType.KrakenX60;
  }
}
