// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.sensors.CanCoderConfig;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Pins value semantics and single-pass configuration resolution for {@link SwerveChassisConfig},
 * {@link TalonFXConfiguration}, and {@link CanCoderConfig}.
 */
class ConfigValueSemanticsTest {
  private static final double kEpsilon = 1e-12;

  @Test
  void resolvedModuleConfigsAreVendorFreeAndPhoenixTranslatorAppliesDefaultsAndCustomizers() {
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("OverCANivore")
            .pigeonId(13)
            .moduleGeometryMeters(
                UnitConversions.inchesToMeters(22.25), UnitConversions.inchesToMeters(21.75))
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                UnitConversions.inchesToMeters(4.0))
            .currentLimitsAmps(110.0, 55.0)
            .driveSlot1(Double.NaN, 2.2, 0.42)
            .configureDriveMotor(d -> d.ClosedLoopRamps.withVoltageClosedLoopRampPeriod(0.05))
            .configureCanCoder(c -> c.absoluteDiscontinuityPoint = 1.0)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, -0.14, true, false),
                new ModuleWiring("Front Right", 8, 7, 11, 0.11),
                new ModuleWiring("Back Left", 2, 1, 9, -0.03),
                new ModuleWiring("Back Right", 6, 5, 10, 0.37))
            .build();

    assertEquals("OverCANivore", cfg.canBus.getName());
    assertEquals(cfg.canBus, cfg.frontLeft.canBus());
    assertEquals(110.0, cfg.frontLeft.driveStatorCurrentLimitAmps(), kEpsilon);
    assertEquals(55.0, cfg.frontLeft.driveSupplyCurrentLimitAmps(), kEpsilon);
    assertEquals(2.2, cfg.brakeDragKSAmps, kEpsilon);
    assertEquals(0.42, cfg.brakeDragKVAmpsPerWheelRps, kEpsilon);
    assertTrue(cfg.frontLeft.useTorqueCurrentControl());
    assertTrue(cfg.frontLeft.driveInverted());

    // Phoenix translation happens strictly at the Phoenix adapter seam.
    TalonFXConfiguration driveA =
        PhoenixSwerveConfigTranslator.buildDriveConfig(cfg.frontLeft, cfg.phoenixCustomizers);
    TalonFXConfiguration driveB =
        PhoenixSwerveConfigTranslator.buildDriveConfig(cfg.frontRight, cfg.phoenixCustomizers);
    TalonFXConfiguration turnA =
        PhoenixSwerveConfigTranslator.buildTurnConfig(cfg.frontLeft, cfg.phoenixCustomizers);
    CanCoderConfig ccA =
        PhoenixSwerveConfigTranslator.buildEncoderConfig(cfg.frontLeft, cfg.phoenixCustomizers);

    assertEquals(NeutralModeValue.Brake, driveA.MotorOutput.NeutralMode);
    assertEquals(NeutralModeValue.Coast, turnA.MotorOutput.NeutralMode);
    assertEquals(110.0, driveA.CurrentLimits.StatorCurrentLimit, kEpsilon);
    assertEquals(55.0, driveA.CurrentLimits.SupplyCurrentLimit, kEpsilon);
    assertEquals(110.0, driveA.TorqueCurrent.PeakForwardTorqueCurrent, kEpsilon);
    assertEquals(1.0, driveA.TorqueCurrent.TorqueNeutralDeadband, kEpsilon);
    assertEquals(12.0, driveA.Voltage.PeakForwardVoltage, kEpsilon);
    assertEquals(-12.0, driveA.Voltage.PeakReverseVoltage, kEpsilon);
    assertEquals(2.2, driveA.Slot1.kS, kEpsilon);
    assertEquals(0.42, driveA.Slot1.kV, kEpsilon);
    assertEquals(0.05, driveA.ClosedLoopRamps.VoltageClosedLoopRampPeriod, kEpsilon);
    assertEquals(12, ccA.CanCoderId);
    assertEquals(-0.14, ccA.Offset, kEpsilon);
    assertEquals(1.0, ccA.absoluteDiscontinuityPoint, kEpsilon);
    assertNotSame(driveA, driveB);
  }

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
    original.CanCoderId = 10;
    original.Offset = 0.25;

    CanCoderConfig copy = new CanCoderConfig(original);

    original.CanCoderId = 12;
    original.Offset = -0.5;

    assertEquals(10, copy.CanCoderId);
    assertEquals(0.25, copy.Offset, kEpsilon);
  }
}
