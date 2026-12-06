// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.sensors.CanCoderConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.Test;

/**
 * Verifies value semantics and canonical {@link ModuleWiring} resolution for {@link
 * SwerveChassisConfig} and underlying hardware config types.
 */
class ConfigValueSemanticsTest {
  private static final double kEpsilon = 1e-12;

  @Test
  void chassisConfigResolvesFourIndependentModulesFromModuleWiring() {
    SwerveChassisConfig chassis =
        SwerveChassisConfig.builder()
            .canBus("OverCANivore")
            .pigeonId(13)
            .moduleGeometryMeters(0.56, 0.55)
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                Units.inchesToMeters(4.0))
            .massKg(68.0)
            .currentLimitsAmps(120.0, 60.0)
            .turnDeadbandDegrees(0.75)
            .driveControlMode(DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC)
            .modules(
                new ModuleWiring(
                    "Front Left",
                    4,
                    3,
                    12,
                    -0.14,
                    InvertedValue.Clockwise_Positive,
                    InvertedValue.CounterClockwise_Positive),
                new ModuleWiring("Front Right", 8, 7, 11, 0.11),
                new ModuleWiring("Back Left", 2, 1, 9, -0.03),
                new ModuleWiring("Back Right", 6, 5, 10, 0.37))
            .build();

    assertEquals("Front Left", chassis.frontLeft.ModuleName);
    assertEquals(4, chassis.frontLeft.driveMotorId);
    assertEquals(3, chassis.frontLeft.turnMotorId);
    assertEquals(12, chassis.frontLeft.EncoderConfig.CanCoderId);
    assertEquals(-0.14, chassis.frontLeft.EncoderConfig.Offset, kEpsilon);
    assertEquals(
        InvertedValue.Clockwise_Positive, chassis.frontLeft.DriveMotorConfig.MotorOutput.Inverted);
    assertEquals(
        InvertedValue.CounterClockwise_Positive,
        chassis.frontRight.DriveMotorConfig.MotorOutput.Inverted);
    assertEquals(0.75, chassis.frontLeft.TurnDeadbandDegrees, kEpsilon);
    assertEquals(DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC, chassis.frontLeft.driveControlMode);
    assertEquals(Units.inchesToMeters(4.0), chassis.frontLeft.WheelDiameter, kEpsilon);
    assertEquals(7.03, chassis.frontLeft.DriveGearRatio, kEpsilon);
    assertEquals(287.0 / 11.0, chassis.frontLeft.TurnGearRatio, kEpsilon);
    assertEquals(
        NeutralModeValue.Brake, chassis.frontLeft.DriveMotorConfig.MotorOutput.NeutralMode);
    assertEquals(NeutralModeValue.Coast, chassis.frontLeft.TurnMotorConfig.MotorOutput.NeutralMode);
    assertEquals(12.0, chassis.frontLeft.DriveMotorConfig.Voltage.PeakForwardVoltage, kEpsilon);
    assertEquals(-12.0, chassis.frontLeft.DriveMotorConfig.Voltage.PeakReverseVoltage, kEpsilon);
    assertTrue(chassis.frontLeft.DriveMotorConfig.Slot0.kV > 0.0);
    assertTrue(chassis.frontLeft.DriveMotorConfig.Slot1.kP >= 12.0);
    assertTrue(chassis.frontLeft.useFOCDrive);
    assertTrue(chassis.frontLeft.useFOCTurn);

    // Resolved corners must not share mutable nested Phoenix config instances.
    assertNotSame(chassis.frontLeft.DriveMotorConfig, chassis.frontRight.DriveMotorConfig);
    assertNotSame(chassis.frontLeft.TurnMotorConfig, chassis.frontRight.TurnMotorConfig);
    assertNotSame(chassis.frontLeft.EncoderConfig, chassis.frontRight.EncoderConfig);
  }

  @Test
  void chassisConfigRequiresModuleWiring() {
    SwerveChassisConfig.Builder builder =
        SwerveChassisConfig.builder()
            .pigeonId(13)
            .moduleGeometryMeters(0.56, 0.55)
            .drivetrain(DCMotor.getKrakenX60Foc(1), 7.03, 26.0, 0.1016)
            .massKg(60.0);
    assertThrows(NullPointerException.class, builder::build);
  }

  /**
   * OverTalonFX and SwerveModuleConfig both snapshot a TalonFXConfiguration with {@code clone()}
   * rather than copying it field by field. That is only safe while the clone reaches the nested
   * config objects too.
   */
  @Test
  void talonFXConfigurationCloneIsDeep() {
    TalonFXConfiguration original = new TalonFXConfiguration();
    original.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
    original.Slot0.withKP(40).withKS(0.15);
    original.CurrentLimits.withStatorCurrentLimit(30.0);

    TalonFXConfiguration copy = original.clone();

    original.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
    original.Slot0.withKP(12).withKS(0.0);
    original.CurrentLimits.withStatorCurrentLimit(60.0);

    assertEquals(NeutralModeValue.Brake, copy.MotorOutput.NeutralMode);
    assertEquals(40.0, copy.Slot0.kP, kEpsilon);
    assertEquals(0.15, copy.Slot0.kS, kEpsilon);
    assertEquals(30.0, copy.CurrentLimits.StatorCurrentLimit, kEpsilon);

    assertNotSame(original.MotorOutput, copy.MotorOutput);
    assertNotSame(original.Slot0, copy.Slot0);
    assertNotSame(original.CurrentLimits, copy.CurrentLimits);
  }

  @Test
  void canCoderConfigCopyIsIndependent() {
    CanCoderConfig original = new CanCoderConfig();
    original.CanCoderId = 9;
    original.Offset = 0.464111328125;

    CanCoderConfig copy = new CanCoderConfig(original);

    original.CanCoderId = 12;
    original.Offset = 0.352294921875;

    assertEquals(9, copy.CanCoderId);
    assertEquals(0.464111328125, copy.Offset, kEpsilon);
  }
}
