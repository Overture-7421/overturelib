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
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.Builder;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;

/**
 * Package-private resolver that builds per-corner Phoenix 6 drive motor, steer motor, and CANcoder
 * configurations for {@link SwerveChassisConfig}.
 */
final class ModuleConfigResolver {
  private static final double kPeakVoltageV = 12.0;
  private static final double kDriveLowerCurrentTimeSec = 0.5;
  private static final double kTurnStatorCurrentLimitAmps = 80.0;
  private static final double kTurnLowerCurrentLimitAmps = 40.0;
  private static final double kTurnLowerCurrentTimeSec = 0.2;

  /** Utility class; not instantiable. */
  private ModuleConfigResolver() {}

  /**
   * Resolves all actuator and encoder configurations for one swerve module corner.
   *
   * @param b chassis builder holding motor customizers, FOC flags, and PID gains
   * @param profile finalized chassis physical profile
   * @param canBus resolved CAN bus handle
   * @param wiring per-corner CAN IDs, encoder zero offset, and inversions
   * @param derivedKV derived drive motor Slot 0 velocity feedforward, in V/rps
   * @param derivedTurnKV derived steer motor velocity feedforward, in V/rps
   * @param slot1Kp derived drive motor Slot 1 torque-current proportional gain, in A/rps
   * @return immutable {@link ResolvedModuleConfig} for this corner
   */
  static ResolvedModuleConfig resolve(
      Builder b,
      ChassisProfile profile,
      CANBus canBus,
      ModuleWiring wiring,
      double derivedKV,
      double derivedTurnKV,
      double slot1Kp) {
    if (wiring == null) {
      throw new NullPointerException("All four swerve modules must be configured via modules(...)");
    }
    TalonFXConfiguration driveCfg = buildDriveConfig(b, profile, wiring, derivedKV, slot1Kp);
    CanCoderConfig encoderCfg = buildEncoderConfig(b, wiring);
    TalonFXConfiguration turnCfg =
        buildTurnConfig(b, profile, wiring, encoderCfg.CanCoderId, derivedTurnKV);
    DriveControlMode mode = resolveControlMode(b);
    boolean useTorqueCurrent =
        mode == DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC
            || (mode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC && b.useFOCDrive);

    return new ResolvedModuleConfig(
        wiring.name(),
        canBus,
        wiring.driveMotorId(),
        wiring.turnMotorId(),
        profile.wheelRadiusMeters() * 2.0,
        profile.driveGearRatio(),
        profile.turnGearRatio(),
        b.couplingGearRatio,
        b.useFOCDrive,
        b.useFOCTurn,
        mode,
        useTorqueCurrent,
        b.turnDeadbandDegrees,
        driveCfg,
        turnCfg,
        encoderCfg);
  }

  /**
   * Builds and customizes the drive TalonFX configuration with Slot 0 (voltage) and Slot 1 (FOC).
   */
  private static TalonFXConfiguration buildDriveConfig(
      Builder b, ChassisProfile profile, ModuleWiring wiring, double derivedKV, double slot1Kp) {
    double statorLimit = profile.statorCurrentLimitAmps();
    TalonFXConfiguration driveCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(statorLimit)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(profile.supplyCurrentLimitAmps())
                    .withSupplyCurrentLowerLimit(b.supplyCurrentLowerLimitAmps)
                    .withSupplyCurrentLowerTime(kDriveLowerCurrentTimeSec))
            .withTorqueCurrent(
                new TorqueCurrentConfigs()
                    .withPeakForwardTorqueCurrent(statorLimit)
                    .withPeakReverseTorqueCurrent(-statorLimit)
                    .withTorqueNeutralDeadband(1.0))
            .withVoltage(
                new VoltageConfigs()
                    .withPeakForwardVoltage(kPeakVoltageV)
                    .withPeakReverseVoltage(-kPeakVoltageV))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(wiring.driveInverted())
                    .withNeutralMode(NeutralModeValue.Brake));
    driveCfg.Feedback.withSensorToMechanismRatio(profile.driveGearRatio());
    driveCfg.Slot0.withKV(derivedKV).withKS(0.2).withKP(0.5);
    driveCfg
        .Slot1
        .withKP(slot1Kp)
        .withKV(0.35)
        .withKS(1.5)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
    if (b.driveMotorCustomizer != null) {
      b.driveMotorCustomizer.accept(driveCfg);
    }
    return driveCfg;
  }

  /** Builds and customizes the absolute CANcoder configuration for one corner. */
  private static CanCoderConfig buildEncoderConfig(Builder b, ModuleWiring wiring) {
    CanCoderConfig encoderCfg = new CanCoderConfig();
    encoderCfg.CanCoderId = wiring.canCoderId();
    encoderCfg.Offset = wiring.encoderOffsetRotations();
    if (b.canCoderCustomizer != null) {
      b.canCoderCustomizer.accept(encoderCfg);
    }
    return encoderCfg;
  }

  /** Builds and customizes the azimuth (steer) TalonFX configuration fused to its CANcoder. */
  private static TalonFXConfiguration buildTurnConfig(
      Builder b,
      ChassisProfile profile,
      ModuleWiring wiring,
      int canCoderId,
      double derivedTurnKV) {
    TalonFXConfiguration turnCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(kTurnStatorCurrentLimitAmps)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(b.turnSupplyCurrentLimitAmps)
                    .withSupplyCurrentLowerLimit(kTurnLowerCurrentLimitAmps)
                    .withSupplyCurrentLowerTime(kTurnLowerCurrentTimeSec))
            .withVoltage(
                new VoltageConfigs()
                    .withPeakForwardVoltage(kPeakVoltageV)
                    .withPeakReverseVoltage(-kPeakVoltageV))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(wiring.turnInverted())
                    .withNeutralMode(NeutralModeValue.Coast));
    turnCfg.ClosedLoopGeneral.withContinuousWrap(true);
    turnCfg
        .Feedback
        .withFeedbackRemoteSensorID(canCoderId)
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withRotorToSensorRatio(profile.turnGearRatio());
    turnCfg.Slot0.withKP(b.turnKP).withKD(b.turnKD).withKS(b.turnKS).withKV(derivedTurnKV);
    if (b.turnMotorCustomizer != null) {
      b.turnMotorCustomizer.accept(turnCfg);
    }
    return turnCfg;
  }

  /** Returns the configured drive control mode, defaulting to torque-current FOC preference. */
  private static DriveControlMode resolveControlMode(Builder b) {
    return b.driveControlMode != null
        ? b.driveControlMode
        : DriveControlMode.PREFER_TORQUE_CURRENT_FOC;
  }
}
