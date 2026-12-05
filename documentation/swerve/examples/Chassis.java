// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import com.ctre.phoenix6.signals.InvertedValue;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import com.overture.lib.subsystems.swerve.SwerveModuleConfig;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * Shelby's drivetrain, built with OvertureLib's declarative {@link SwerveChassisConfig}.
 *
 * <p>No manual kV, no 10-method override boilerplate, and no separate teleop acceleration caps:
 * free speed, nominal feedforward, COM weight transfer, online carpet grip, and battery-sag current
 * budgeting are derived automatically from CAD facts.
 */
public class Chassis extends SwerveChassis {
  public Chassis() {
    super(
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
            .massKg(68.04)
            .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
            .currentLimitsAmps(120.0, 60.0)
            .modules(
                module("Front Left", 4, 3, 12, -0.147705078125),
                module("Front Right", 8, 7, 11, 0.116943359375),
                module("Back Left", 2, 1, 9, -0.035888671875),
                module("Back Right", 6, 5, 10, 0.37744140625))
            .build());
    resetHeading();
  }

  private static SwerveModuleConfig module(
      String name, int driveId, int turnId, int encoderId, double encoderOffset) {
    SwerveModuleConfig config = new SwerveModuleConfig(driveId, turnId);
    config.ModuleName = name;
    config.EncoderConfig.CanCoderId = encoderId;
    config.EncoderConfig.Offset = encoderOffset;
    config.useFOCDrive = true;
    config.useFOCTurn = true;
    config.DriveMotorConfig.CurrentLimits.StatorCurrentLimit = 120.0;
    config.DriveMotorConfig.CurrentLimits.SupplyCurrentLimit = 60.0;
    config.TurnMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.TurnMotorConfig.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.TurnMotorConfig.Slot0.withKP(75.0).withKD(0.40).withKS(0.15);
    config.TurnMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    config.DriveMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    return config;
  }
}
