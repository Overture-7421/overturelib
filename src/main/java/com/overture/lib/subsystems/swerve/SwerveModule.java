// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * A single swerve corner: translates between physical robot/wheel units and {@link SwerveModuleIO},
 * applying azimuth optimization, cubic cosine scaling, turn deadband, standstill passive braking,
 * and FOC/voltage mode selection.
 *
 * <p>Owned internally by {@link PhoenixDrivetrainIO} (not a separate command subsystem). All
 * hardware calls go through {@link SwerveModuleIO} so every control branch can be tested in JUnit
 * without Phoenix native libraries.
 */
final class SwerveModule {
  private static final double kTurnDeadbandMaxSpeedMps = 0.05;
  private static final double kTurnDeadbandMaxVelRps = 0.02;
  private static final double kIdleCmdSpeedMps = 0.03;
  private static final double kIdleMeasuredSpeedMps = 0.06;
  private static final double kIdleFeedForwardAmps = 2.0;

  private final SwerveModuleConfig config;
  private final SwerveModuleIO io;
  private final SwerveModuleIO.Inputs inputs = new SwerveModuleIO.Inputs();
  private final double wheelCircumferenceMeters;
  private final boolean useTorqueCurrentControl;

  private SwerveModuleState targetState = new SwerveModuleState();
  private final SwerveModuleState latestState = new SwerveModuleState();
  private final SwerveModulePosition latestPosition = new SwerveModulePosition();

  private final String feedForwardPath;
  private final String appliedVoltagePath;

  SwerveModule(SwerveModuleConfig config) {
    this(prepareConfig(config), null);
  }

  SwerveModule(SwerveModuleConfig config, SwerveModuleIO io) {
    this.config = prepareConfig(config);
    this.wheelCircumferenceMeters = Math.PI * this.config.WheelDiameter;
    this.useTorqueCurrentControl = resolveTorqueCurrentMode(this.config);
    this.io = io != null ? io : new PhoenixSwerveModuleIO(this.config);

    String base = "/Swerve/Modules/" + this.config.ModuleName;
    this.feedForwardPath = base + "/FeedForward";
    this.appliedVoltagePath = base + "/AppliedVoltage";
  }

  private static SwerveModuleConfig prepareConfig(SwerveModuleConfig raw) {
    SwerveModuleConfig copy = new SwerveModuleConfig(Objects.requireNonNull(raw, "config"));
    if (resolveTorqueCurrentMode(copy)
        && copy.DriveMotorConfig.Slot1.kP == 0.0
        && copy.DriveMotorConfig.Slot1.kS == 0.0) {
      copy.DriveMotorConfig.Slot1.withKP(14.0)
          .withKV(0.35)
          .withKS(1.5)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
    }
    return copy;
  }

  private static boolean resolveTorqueCurrentMode(SwerveModuleConfig cfg) {
    return cfg.driveControlMode == DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC
        || (cfg.driveControlMode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC && cfg.useFOCDrive);
  }

  SwerveModuleState getState() {
    return latestState;
  }

  SwerveModulePosition getPosition() {
    return latestPosition;
  }

  SwerveModuleState getTargetState() {
    return targetState;
  }

  double getVoltageDrive() {
    return inputs.driveVoltageV;
  }

  double getDriveStatorCurrentAmps() {
    return inputs.driveStatorCurrentA;
  }

  double getDriveSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentA;
  }

  boolean isUsingTorqueCurrentControl() {
    return useTorqueCurrentControl;
  }

  double getWheelCircumferenceMeters() {
    return wheelCircumferenceMeters;
  }

  /**
   * Optimizes and cubic-cosine-scales ({@code cos^3}) a setpoint state against this module's live
   * azimuth. Preserves >98.8% thrust within 5 deg while cutting sideways shove in half during large
   * azimuth snaps; check {@link #wasAngleFlipped(Rotation2d, Rotation2d)} for feedforward sign.
   */
  SwerveModuleState conditionTargetState(SwerveModuleState state) {
    SwerveModuleState cmd = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    cmd.optimize(latestState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(latestState.angle).getCos());
    cmd.speedMetersPerSecond *= cosErr * cosErr * cosErr;
    return cmd;
  }

  static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  /**
   * Commands the module with 1000 Hz onboard TalonFX velocity control ({@code
   * VelocityTorqueCurrentFOC} or {@code VelocityVoltage}), grip- and battery-clamped feedforward,
   * and passive {@code 0 V} neutral brake at standstill so motors never hunt inside gear lash.
   */
  void setState(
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

    commandTurn(cmd, azimuthVelocityRadPerSec);
    commandDrive(
        cmd,
        signedScale,
        feedforwardAccelMps2,
        feedforwardStatorAmps,
        feedforwardVolts,
        brakeOverride);
  }

  private void commandTurn(SwerveModuleState cmd, double azimuthVelocityRadPerSec) {
    double azimuthVelRps = azimuthVelocityRadPerSec / (2.0 * Math.PI);
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(latestState.angle).getDegrees());
    boolean withinDeadband =
        azimuthErrorDeg <= config.TurnDeadbandDegrees
            && Math.abs(cmd.speedMetersPerSecond) < kTurnDeadbandMaxSpeedMps
            && Math.abs(azimuthVelRps) < kTurnDeadbandMaxVelRps;
    if (withinDeadband) {
      io.setTurnZeroVolts();
    } else {
      io.setTurnPosition(cmd.angle.getRotations(), azimuthVelRps, config.useFOCTurn);
    }
  }

  private void commandDrive(
      SwerveModuleState cmd,
      double signedScale,
      double feedforwardAccelMps2,
      double feedforwardStatorAmps,
      double feedforwardVolts,
      boolean brakeOverride) {
    double effFfAmps = signedScale * feedforwardStatorAmps;
    boolean idleAtRest =
        Math.abs(cmd.speedMetersPerSecond) < kIdleCmdSpeedMps
            && Math.abs(latestState.speedMetersPerSecond) < kIdleMeasuredSpeedMps
            && Math.abs(effFfAmps) < kIdleFeedForwardAmps;
    if (idleAtRest) {
      io.setDriveIdleBrake();
      return;
    }

    double wheelRps = cmd.speedMetersPerSecond / wheelCircumferenceMeters;
    if (useTorqueCurrentControl) {
      io.setDriveVelocityTorqueCurrent(wheelRps, effFfAmps);
    } else {
      double wheelAccelRps2 =
          config.DriveMotorConfig.Slot0.kA > 0.0
              ? (signedScale * feedforwardAccelMps2) / wheelCircumferenceMeters
              : 0.0;
      io.setDriveVelocityVoltage(
          wheelRps,
          wheelAccelRps2,
          signedScale * feedforwardVolts,
          config.useFOCDrive,
          brakeOverride);
    }
  }

  /** Commands open-loop drive voltage while holding the azimuth straight at 0 degrees (SysId). */
  void setVoltageDriveStraight(double volts) {
    io.setTurnPosition(0.0, 0.0, config.useFOCTurn);
    io.setDriveVoltage(volts, config.useFOCDrive);
  }

  /** Sets raw drive voltage without touching azimuth. */
  void setVoltageDrive(double volts) {
    io.setDriveVoltage(volts, config.useFOCDrive);
  }

  BaseStatusSignal[] getInputSignals() {
    return io.getInputSignals();
  }

  CANBus getCanBus() {
    return config.CanBus;
  }

  void readInputs() {
    io.readInputs(inputs);
    Rotation2d angle = Rotation2d.fromRotations(inputs.turnAngleRotations);
    latestState.speedMetersPerSecond = inputs.driveVelocityRps * wheelCircumferenceMeters;
    latestState.angle = angle;
    latestPosition.distanceMeters = inputs.drivePositionRotations * wheelCircumferenceMeters;
    latestPosition.angle = angle;
  }

  void updateConnectionAlerts() {
    io.updateConnectionAlerts();
  }

  void logTelemetry() {
    Logging.logDouble(
        feedForwardPath,
        inputs.driveFeedForward,
        useTorqueCurrentControl ? "A" : "V",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(appliedVoltagePath, getVoltageDrive(), "V", Logging.Destination.LOG_ONLY);
  }
}
