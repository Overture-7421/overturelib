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
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.Test;

/**
 * Pins value semantics and single-pass configuration resolution for {@link SwerveChassisConfig},
 * {@link TalonFXConfiguration}, and {@link CanCoderConfig}.
 */
class ConfigValueSemanticsTest {
  private static final double kEpsilon = 1e-12;

  @Test
  void resolvedModuleConfigsAreIndependentAndSyncCustomSlot1Gains() {
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("OverCANivore")
            .pigeonId(13)
            .moduleGeometryMeters(Units.inchesToMeters(22.25), Units.inchesToMeters(21.75))
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                Units.inchesToMeters(4.0))
            .currentLimitsAmps(110.0, 55.0)
            .configureDriveMotor(d -> d.Slot1.withKS(2.2).withKV(0.42))
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, -0.14),
                new ModuleWiring("Front Right", 8, 7, 11, 0.11),
                new ModuleWiring("Back Left", 2, 1, 9, -0.03),
                new ModuleWiring("Back Right", 6, 5, 10, 0.37))
            .build();

    assertEquals("OverCANivore", cfg.canBus.getName());
    assertEquals(cfg.canBus, cfg.frontLeft.canBus());
    assertEquals(110.0, cfg.frontLeft.driveMotorConfig().CurrentLimits.StatorCurrentLimit, kEpsilon);
    assertEquals(55.0, cfg.frontLeft.driveMotorConfig().CurrentLimits.SupplyCurrentLimit, kEpsilon);
    assertEquals(110.0, cfg.frontLeft.driveMotorConfig().TorqueCurrent.PeakForwardTorqueCurrent, kEpsilon);
    assertEquals(2.2, cfg.brakeDragKSAmps, kEpsilon);
    assertEquals(0.42, cfg.brakeDragKVAmpsPerWheelRps, kEpsilon);
    assertTrue(cfg.frontLeft.useTorqueCurrentControl());

    // Defensive copies returned to callers cannot mutate the resolved config.
    TalonFXConfiguration copyA = cfg.frontLeft.driveMotorConfig();
    copyA.Slot1.withKS(99.0);
    assertEquals(2.2, cfg.frontLeft.driveMotorConfig().Slot1.kS, kEpsilon);
    assertNotSame(cfg.frontLeft.driveMotorConfig(), cfg.frontRight.driveMotorConfig());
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
