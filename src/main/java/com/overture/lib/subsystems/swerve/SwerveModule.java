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
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import com.overture.lib.subsystems.swerve.SwerveModuleConfig.DriveControlMode;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/**
 * A single swerve module: one drive motor, one turn motor, and one absolute encoder.
 *
 * <p>Owned by {@link SwerveChassis} as a plain hardware component (not a separate command
 * subsystem). All sensors are refreshed in one batched CAN call per bus by the chassis.
 */
public class SwerveModule {
  private final SwerveModuleConfig config;
  private final double wheelCircumferenceMeters;
  private final boolean useTorqueCurrentControl;

  private final OverTalonFX driveMotor;
  private final OverTalonFX turnMotor;
  private final OverCANCoder canCoder;

  // Batched sensor signals (refreshed once per loop by SwerveChassis).
  private final StatusSignal<Angle> drivePositionSignal;
  private final StatusSignal<AngularVelocity> driveVelocitySignal;
  private final StatusSignal<Voltage> driveVoltageSignal;
  private final StatusSignal<Double> driveFeedForwardSignal;
  private final StatusSignal<Current> driveStatorCurrentSignal;
  private final StatusSignal<Current> driveSupplyCurrentSignal;
  private final StatusSignal<Angle> turnAngleSignal;
  private final StatusSignal<AngularVelocity> turnVelocitySignal;
  private final BaseStatusSignal[] inputSignals;

  private SwerveModuleState targetState = new SwerveModuleState();
  private final SwerveModuleState latestState = new SwerveModuleState();
  private final SwerveModulePosition latestPosition = new SwerveModulePosition();

  private final PositionVoltage turnVoltage = new PositionVoltage(0);
  private final VelocityVoltage driveVelocityVoltage = new VelocityVoltage(0);
  private final VelocityTorqueCurrentFOC driveVelocityTorqueCurrent =
      new VelocityTorqueCurrentFOC(0);
  private final VoltageOut driveVoltageOut = new VoltageOut(0);
  private final VoltageOut turnVoltageOut = new VoltageOut(0);

  private final String feedForwardPath;
  private final String appliedVoltagePath;

  public SwerveModule(SwerveModuleConfig config) {
    this.config = new SwerveModuleConfig(config);
    this.wheelCircumferenceMeters = Math.PI * this.config.WheelDiameter;
    this.useTorqueCurrentControl =
        this.config.driveControlMode == DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC
            || (this.config.driveControlMode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC
                && this.config.useFOCDrive);
    if (this.useTorqueCurrentControl
        && this.config.DriveMotorConfig.Slot1.kP == 0.0
        && this.config.DriveMotorConfig.Slot1.kS == 0.0) {
      this.config.DriveMotorConfig.Slot1.withKP(14.0)
          .withKV(0.35)
          .withKS(1.5)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
    }

    this.config.TurnMotorConfig.ClosedLoopGeneral.withContinuousWrap(true);
    this.config.TurnMotorConfig.Feedback.withFeedbackRemoteSensorID(
            this.config.EncoderConfig.CanCoderId)
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withRotorToSensorRatio(this.config.TurnGearRatio);
    this.config.DriveMotorConfig.Feedback.withSensorToMechanismRatio(this.config.DriveGearRatio);

    this.driveMotor =
        new OverTalonFX(this.config.DriveMotorConfig, this.config.driveMotorId, this.config.CanBus);
    this.turnMotor =
        new OverTalonFX(this.config.TurnMotorConfig, this.config.turnMotorId, this.config.CanBus);
    this.canCoder = new OverCANCoder(this.config.EncoderConfig, this.config.CanBus);

    turnMotor.setControl(turnVoltage.withPosition(0).withEnableFOC(this.config.useFOCTurn));
    driveMotor.setPosition(0);

    drivePositionSignal = driveMotor.getPosition(false);
    driveVelocitySignal = driveMotor.getVelocity(false);
    driveVoltageSignal = driveMotor.getMotorVoltage(false);
    driveFeedForwardSignal = driveMotor.getClosedLoopFeedForward(false);
    driveStatorCurrentSignal = driveMotor.getTorqueCurrent(false);
    driveSupplyCurrentSignal = driveMotor.getSupplyCurrent(false);
    turnAngleSignal = canCoder.getAbsolutePosition(false);
    turnVelocitySignal = canCoder.getVelocity(false);

    // High-rate odometry & control signals on the signals actually read.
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

    String base = "/Swerve/Modules/" + this.config.ModuleName;
    feedForwardPath = base + "/FeedForward";
    appliedVoltagePath = base + "/AppliedVoltage";
  }

  public SwerveModuleState getState() {
    return latestState;
  }

  public SwerveModulePosition getPosition() {
    return latestPosition;
  }

  public SwerveModuleState getTargetState() {
    return targetState;
  }

  public double getVoltageDrive() {
    return driveVoltageSignal.getValueAsDouble();
  }

  public double getDriveStatorCurrentAmps() {
    return driveStatorCurrentSignal.getValueAsDouble();
  }

  public double getDriveSupplyCurrentAmps() {
    return driveSupplyCurrentSignal.getValueAsDouble();
  }

  public boolean isUsingTorqueCurrentControl() {
    return useTorqueCurrentControl;
  }

  public double getWheelCircumferenceMeters() {
    return wheelCircumferenceMeters;
  }

  /**
   * Optimizes and cubic-cosine-scales ({@code cos^3}) a setpoint state against this module's live
   * azimuth. Preserves >98.8% thrust within 5 deg while cutting sideways shove in half during large
   * azimuth snaps; check {@link #wasAngleFlipped(Rotation2d, Rotation2d)} for feedforward sign.
   */
  public SwerveModuleState conditionTargetState(SwerveModuleState state) {
    SwerveModuleState cmd = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    cmd.optimize(latestState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(latestState.angle).getCos());
    cmd.speedMetersPerSecond *= cosErr * cosErr * cosErr;
    return cmd;
  }

  public static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  /**
   * Commands the module with 1000 Hz onboard TalonFX velocity control ({@link
   * VelocityTorqueCurrentFOC} or {@link VelocityVoltage}), grip- and battery-clamped feedforward,
   * and passive {@code 0 V} neutral brake at standstill so motors never hunt inside gear lash.
   */
  public void setState(
      SwerveModuleState state,
      double azimuthVelocityRadPerSec,
      double feedforwardAccelMps2,
      double feedforwardStatorAmps,
      double feedforwardVolts,
      boolean brakeOverride) {
    SwerveModuleState cmd = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    cmd.optimize(latestState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(latestState.angle).getCos());
    double cosScale = cosErr * cosErr * cosErr;
    cmd.speedMetersPerSecond *= cosScale;
    boolean flipped = wasAngleFlipped(state.angle, cmd.angle);
    double signedScale = (flipped ? -1.0 : 1.0) * cosScale;
    targetState = cmd;

    double azimuthVelRps = azimuthVelocityRadPerSec / (2.0 * Math.PI);
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(latestState.angle).getDegrees());
    if (azimuthErrorDeg <= config.TurnDeadbandDegrees
        && Math.abs(cmd.speedMetersPerSecond) < 0.05
        && Math.abs(azimuthVelRps) < 0.02) {
      turnMotor.setControl(turnVoltageOut.withOutput(0.0));
    } else {
      turnMotor.setControl(
          turnVoltage
              .withPosition(cmd.angle.getRotations())
              .withVelocity(azimuthVelRps)
              .withEnableFOC(config.useFOCTurn)
              .withSlot(0));
    }

    double effFfAmps = signedScale * feedforwardStatorAmps;
    boolean idleAtRest =
        Math.abs(cmd.speedMetersPerSecond) < 0.03
            && Math.abs(latestState.speedMetersPerSecond) < 0.06
            && Math.abs(effFfAmps) < 2.0;
    if (idleAtRest) {
      driveMotor.setControl(driveVoltageOut.withOutput(0.0).withOverrideBrakeDurNeutral(true));
      return;
    }

    double wheelRps = cmd.speedMetersPerSecond / wheelCircumferenceMeters;
    if (useTorqueCurrentControl) {
      driveMotor.setControl(
          driveVelocityTorqueCurrent
              .withVelocity(wheelRps)
              .withFeedForward(effFfAmps)
              .withOverrideCoastDurNeutral(false)
              .withSlot(1));
    } else {
      double wheelAccelRps2 =
          config.DriveMotorConfig.Slot0.kA > 0.0
              ? (signedScale * feedforwardAccelMps2) / wheelCircumferenceMeters
              : 0.0;
      driveMotor.setControl(
          driveVelocityVoltage
              .withVelocity(wheelRps)
              .withAcceleration(wheelAccelRps2)
              .withFeedForward(signedScale * feedforwardVolts)
              .withEnableFOC(config.useFOCDrive)
              .withOverrideBrakeDurNeutral(brakeOverride)
              .withSlot(0));
    }
  }

  /** Commands open-loop drive voltage while holding the azimuth straight at 0 degrees (SysId). */
  public void setVoltageDriveStraight(double volts) {
    turnMotor.setControl(
        turnVoltage.withPosition(0.0).withEnableFOC(config.useFOCTurn).withSlot(0));
    driveMotor.setControl(driveVoltageOut.withOutput(volts).withEnableFOC(config.useFOCDrive));
  }

  /** Sets raw drive voltage without touching azimuth. */
  public void setVoltageDrive(double volts) {
    driveMotor.setControl(driveVoltageOut.withOutput(volts).withEnableFOC(config.useFOCDrive));
  }

  BaseStatusSignal[] getInputSignals() {
    return inputSignals;
  }

  CANBus getCanBus() {
    return config.CanBus;
  }

  void readInputs() {
    double compensatedTurnRot =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAngleSignal, turnVelocitySignal);
    double compensatedDriveRot =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
            drivePositionSignal, driveVelocitySignal);
    Rotation2d angle = Rotation2d.fromRotations(compensatedTurnRot);
    latestState.speedMetersPerSecond =
        driveVelocitySignal.getValueAsDouble() * wheelCircumferenceMeters;
    latestState.angle = angle;
    latestPosition.distanceMeters = compensatedDriveRot * wheelCircumferenceMeters;
    latestPosition.angle = angle;
  }

  void updateConnectionAlerts() {
    driveMotor.updateConnectionAlert();
    turnMotor.updateConnectionAlert();
    canCoder.updateConnectionAlert();
  }

  void logTelemetry() {
    Logging.logDouble(
        feedForwardPath,
        driveFeedForwardSignal.getValueAsDouble(),
        useTorqueCurrentControl ? "A" : "V",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(appliedVoltagePath, getVoltageDrive(), "V", Logging.Destination.LOG_ONLY);
  }
}
