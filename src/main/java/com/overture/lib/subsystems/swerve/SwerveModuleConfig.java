// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.sensors.CanCoderConfig;

/**
 * Resolved per-module configuration owned internally by {@link SwerveChassisConfig} and consumed by
 * {@link SwerveModule} and {@link PhoenixSwerveModuleIO}.
 *
 * <p>Robot code supplies immutable {@link ModuleWiring} and shared drivetrain facts on {@link
 * SwerveChassisConfig.Builder}; this class holds the derived TalonFX and CANcoder settings for one
 * corner.
 */
class SwerveModuleConfig {
  /**
   * Configuration of the drive motor.
   *
   * <p>Voltage velocity gains live in {@code Slot0} (volts per wheel rps). Torque-current velocity
   * gains live in {@code Slot1} (amps per wheel rps); if left zeroed, {@link SwerveModule} seeds
   * safe defaults automatically.
   */
  TalonFXConfiguration DriveMotorConfig = driveInit();

  /**
   * Drive closed-loop control mode. Defaults to {@link DriveControlMode#PREFER_TORQUE_CURRENT_FOC}.
   */
  DriveControlMode driveControlMode = DriveControlMode.PREFER_TORQUE_CURRENT_FOC;

  /** Configuration of the turn motor. */
  TalonFXConfiguration TurnMotorConfig = turnInit();

  /** Configuration of the absolute encoder. */
  CanCoderConfig EncoderConfig = new CanCoderConfig();

  /** Name used to key this module in telemetry. */
  String ModuleName = "";

  /** CAN bus every device on this module lives on. */
  CANBus CanBus = null;

  /** Wheel diameter, in meters. */
  double WheelDiameter = 0.1016;

  /** Gear ratio between the turn rotor and the module azimuth. */
  double TurnGearRatio = 1.0;

  /** Gear ratio between the drive rotor and the wheel. */
  double DriveGearRatio = 1.0;

  /** CAN id of the drive motor. */
  int driveMotorId;

  /** CAN id of the turn motor. */
  int turnMotorId;

  /** Whether the drive motor's control requests use Field Oriented Control. */
  boolean useFOCDrive = false;

  /** Whether the turn motor's control requests use Field Oriented Control. */
  boolean useFOCTurn = false;

  /**
   * How close the azimuth has to be, in degrees, before the turn motor is left alone.
   *
   * <p>Inside this band the module is commanded zero volts instead of holding a position loop, so
   * it stops chasing encoder noise while the robot is standing still. Zero disables it and restores
   * a loop that is always active.
   */
  double TurnDeadbandDegrees = 0.5;

  SwerveModuleConfig(int driveMotorId, int turnMotorId) {
    this.driveMotorId = driveMotorId;
    this.turnMotorId = turnMotorId;
  }

  SwerveModuleConfig(SwerveModuleConfig other) {
    DriveMotorConfig = other.DriveMotorConfig.clone();
    TurnMotorConfig = other.TurnMotorConfig.clone();
    EncoderConfig = new CanCoderConfig(other.EncoderConfig);
    ModuleName = other.ModuleName;
    CanBus = other.CanBus;
    WheelDiameter = other.WheelDiameter;
    TurnGearRatio = other.TurnGearRatio;
    DriveGearRatio = other.DriveGearRatio;
    TurnDeadbandDegrees = other.TurnDeadbandDegrees;
    this.driveMotorId = other.driveMotorId;
    this.turnMotorId = other.turnMotorId;
    this.useFOCDrive = other.useFOCDrive;
    this.useFOCTurn = other.useFOCTurn;
    this.driveControlMode = other.driveControlMode;
  }

  static TalonFXConfiguration driveInit() {
    return new TalonFXConfiguration()
        .withCurrentLimits(
            new CurrentLimitsConfigs()
                .withStatorCurrentLimitEnable(true)
                .withStatorCurrentLimit(120.0)
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLimit(70.0)
                .withSupplyCurrentLowerLimit(40)
                .withSupplyCurrentLowerTime(0.5))
        .withTorqueCurrent(
            new TorqueCurrentConfigs()
                .withPeakForwardTorqueCurrent(120.0)
                .withPeakReverseTorqueCurrent(-120.0)
                .withTorqueNeutralDeadband(1.0))
        .withVoltage(
            new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake));
  }

  static TalonFXConfiguration turnInit() {
    return new TalonFXConfiguration()
        .withCurrentLimits(
            new CurrentLimitsConfigs()
                .withStatorCurrentLimitEnable(true)
                .withStatorCurrentLimit(80.0)
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLimit(80.0)
                .withSupplyCurrentLowerLimit(40)
                .withSupplyCurrentLowerTime(0.2))
        .withVoltage(
            new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast));
  }
}
