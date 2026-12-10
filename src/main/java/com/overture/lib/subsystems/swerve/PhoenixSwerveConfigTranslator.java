// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.PhoenixCustomizers;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import java.util.Objects;

/**
 * Package-private Phoenix 6 configuration translator owned behind {@link PhoenixSwerveModuleIO}.
 *
 * <p>Translates immutable, vendor-free {@link ResolvedModuleConfig} values into CTRE {@link
 * TalonFXConfiguration} and {@link CanCoderConfig} instances and applies optional Phoenix
 * customizer escape hatches only at the hardware adapter seam.
 */
final class PhoenixSwerveConfigTranslator {
  private static final double kPeakVoltageV = 12.0;
  private static final double kDriveLowerCurrentTimeSec = 0.5;
  private static final double kTurnStatorCurrentLimitAmps = 80.0;
  private static final double kTurnLowerCurrentLimitAmps = 40.0;
  private static final double kTurnLowerCurrentTimeSec = 0.2;

  /** Utility class; not instantiable. */
  private PhoenixSwerveConfigTranslator() {}

  /**
   * Translates {@code config} into a Phoenix 6 drive {@link TalonFXConfiguration} with Slot 0
   * (voltage) and Slot 1 (torque-current FOC) gains and applies any drive motor customizer.
   *
   * @param config immutable resolved swerve corner configuration
   * @param customizers optional Phoenix escape-hatch customizer bundle (nullable)
   * @return ready-to-apply Phoenix 6 drive motor configuration
   */
  static TalonFXConfiguration buildDriveConfig(
      ResolvedModuleConfig config, PhoenixCustomizers customizers) {
    Objects.requireNonNull(config, "config");
    double statorLimit = config.driveStatorCurrentLimitAmps();
    TalonFXConfiguration driveCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(buildDriveCurrentLimits(config))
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
                    .withInverted(toInvertedValue(config.driveInverted()))
                    .withNeutralMode(NeutralModeValue.Brake));
    driveCfg.Feedback.withSensorToMechanismRatio(config.driveGearRatio());
    driveCfg
        .Slot0
        .withKV(config.driveSlot0KV())
        .withKS(config.driveSlot0KS())
        .withKP(config.driveSlot0KP())
        .withKA(config.driveSlot0KA());
    driveCfg
        .Slot1
        .withKP(config.driveSlot1KP())
        .withKV(config.driveSlot1KV())
        .withKS(config.driveSlot1KS())
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
    if (customizers != null && customizers.driveMotor() != null) {
      customizers.driveMotor().accept(driveCfg);
    }
    return driveCfg;
  }

  /** Builds Phoenix drive {@link CurrentLimitsConfigs} from resolved swerve limits. */
  private static CurrentLimitsConfigs buildDriveCurrentLimits(ResolvedModuleConfig config) {
    return new CurrentLimitsConfigs()
        .withStatorCurrentLimitEnable(true)
        .withStatorCurrentLimit(config.driveStatorCurrentLimitAmps())
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(config.driveSupplyCurrentLimitAmps())
        .withSupplyCurrentLowerLimit(config.driveSupplyCurrentLowerLimitAmps())
        .withSupplyCurrentLowerTime(kDriveLowerCurrentTimeSec);
  }

  /**
   * Translates {@code config} into a Phoenix 6 azimuth (steer) {@link TalonFXConfiguration} fused
   * to the corner's CANcoder and applies any turn motor customizer.
   *
   * @param config immutable resolved swerve corner configuration
   * @param customizers optional Phoenix escape-hatch customizer bundle (nullable)
   * @return ready-to-apply Phoenix 6 turn motor configuration
   */
  static TalonFXConfiguration buildTurnConfig(
      ResolvedModuleConfig config, PhoenixCustomizers customizers) {
    Objects.requireNonNull(config, "config");
    TalonFXConfiguration turnCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(kTurnStatorCurrentLimitAmps)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(config.turnSupplyCurrentLimitAmps())
                    .withSupplyCurrentLowerLimit(kTurnLowerCurrentLimitAmps)
                    .withSupplyCurrentLowerTime(kTurnLowerCurrentTimeSec))
            .withVoltage(
                new VoltageConfigs()
                    .withPeakForwardVoltage(kPeakVoltageV)
                    .withPeakReverseVoltage(-kPeakVoltageV))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(toInvertedValue(config.turnInverted()))
                    .withNeutralMode(NeutralModeValue.Coast));
    turnCfg.ClosedLoopGeneral.withContinuousWrap(true);
    turnCfg
        .Feedback
        .withFeedbackRemoteSensorID(config.canCoderId())
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withRotorToSensorRatio(config.turnGearRatio());
    turnCfg
        .Slot0
        .withKP(config.turnKP())
        .withKD(config.turnKD())
        .withKS(config.turnKS())
        .withKV(config.turnKV());
    if (customizers != null && customizers.turnMotor() != null) {
      customizers.turnMotor().accept(turnCfg);
    }
    return turnCfg;
  }

  /**
   * Translates {@code config} into a {@link CanCoderConfig} and applies any CANcoder customizer.
   *
   * @param config immutable resolved swerve corner configuration
   * @param customizers optional Phoenix escape-hatch customizer bundle (nullable)
   * @return ready-to-apply CANcoder configuration
   */
  static CanCoderConfig buildEncoderConfig(
      ResolvedModuleConfig config, PhoenixCustomizers customizers) {
    Objects.requireNonNull(config, "config");
    CanCoderConfig encoderCfg = new CanCoderConfig();
    encoderCfg.CanCoderId = config.canCoderId();
    encoderCfg.Offset = config.encoderOffsetRotations();
    if (customizers != null && customizers.canCoder() != null) {
      customizers.canCoder().accept(encoderCfg);
    }
    return encoderCfg;
  }

  /** Maps library boolean inversion to CTRE {@link InvertedValue}. */
  private static InvertedValue toInvertedValue(boolean clockwisePositive) {
    return clockwisePositive
        ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
  }
}
