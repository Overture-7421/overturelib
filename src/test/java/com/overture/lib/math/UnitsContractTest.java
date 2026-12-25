// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.overture.lib.subsystems.swerve.ModuleWiring;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Pins down the unit contracts the port relies on when talking to Phoenix 6 and WPILib.
 *
 * <p>The C++ original used a units library that converted implicitly at every call boundary. The
 * Java port passes raw doubles, so these conversions are load bearing: getting one wrong compiles
 * cleanly and misbehaves only on the robot. Each test below documents one such boundary.
 */
class UnitsContractTest {
  private static final double kEpsilon = 1e-9;

  /**
   * SwerveModule feeds the turn setpoint to PositionVoltage.withPosition(double), which Phoenix 6
   * documents as rotations. The C++ passed angle.Degrees() and let the units library convert. Using
   * getDegrees() here instead of getRotations() would be a silent 360x error.
   */
  @Test
  void rotation2dToPhoenixRotations() {
    assertEquals(0.125, Rotation2d.fromDegrees(45).getRotations(), kEpsilon);
    assertEquals(0.25, Rotation2d.fromDegrees(90).getRotations(), kEpsilon);
    // WPILib 2027 stores a Rotation2d as cos/sin only, so a full turn reads back as zero. Anything
    // that needs a continuous multi-turn angle must not round-trip it through Rotation2d.
    assertEquals(0.0, Rotation2d.fromDegrees(360).getRotations(), kEpsilon);
    assertEquals(-0.5, Rotation2d.fromDegrees(-180).getRotations(), kEpsilon);
  }

  /**
   * SwerveModule reads the CANcoder absolute position, documented as rotations, and builds a
   * Rotation2d from it. The C++ assigned it to a units::degree_t, which converted turns to degrees
   * on the way in.
   */
  @Test
  void phoenixRotationsToRotation2d() {
    assertEquals(90.0, Rotation2d.fromRotations(0.25).getDegrees(), 1e-12);
    assertEquals(Math.PI, Rotation2d.fromRotations(0.5).getRadians(), 1e-12);
  }

  /**
   * Pins the swerve module defaults carried over from the C++ ModuleConfig.h. The wheel diameter in
   * particular is the factor SwerveModule multiplies drive rotations by, so a regression here
   * silently rescales odometry.
   *
   * <p>The conversion itself lives in SwerveModule.periodic(), which needs real devices and so is
   * not reachable from a plain unit test. This covers the inputs to it, not the arithmetic.
   */
  @Test
  void swerveChassisConfigDefaults() {
    SwerveChassisConfig config =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
            .drivetrain(DCMotor.getKrakenX60Foc(1), 7.03, 21.4, 0.1016)
            .modules(
                new ModuleWiring("FL", 1, 2, 10, 0.0),
                new ModuleWiring("FR", 3, 4, 11, 0.0),
                new ModuleWiring("BL", 5, 6, 12, 0.0),
                new ModuleWiring("BR", 7, 8, 13, 0.0))
            .build();

    assertEquals(0.1016, config.frontLeft.wheelDiameterMeters(), 1e-12);
    assertEquals(7.03, config.frontLeft.driveGearRatio(), 1e-12);
    assertEquals(21.4, config.frontLeft.turnGearRatio(), 1e-12);
    assertEquals(40.0, config.frontLeft.driveSupplyCurrentLowerLimitAmps(), 1e-12);
    assertEquals(
        config.profile.statorCurrentLimitAmps(),
        config.frontLeft.driveStatorCurrentLimitAmps(),
        1e-12);
    assertEquals(40.0, config.frontLeft.turnSupplyCurrentLimitAmps(), 1e-12);
    assertEquals(75.0, config.frontLeft.turnKP(), 1e-12);
  }

  @Test
  void resolvedModuleConfigsHaveIndependentValueSemantics() {
    SwerveChassisConfig config =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
            .drivetrain(DCMotor.getKrakenX60Foc(1), 7.03, 21.4, 0.1016)
            .modules(
                new ModuleWiring("FL", 1, 2, 10, 0.0),
                new ModuleWiring("FR", 3, 4, 11, 0.0),
                new ModuleWiring("BL", 5, 6, 12, 0.0),
                new ModuleWiring("BR", 7, 8, 13, 0.0))
            .build();

    assertNotEquals(config.frontLeft, config.frontRight);
    assertEquals(75.0, config.frontLeft.turnKP(), 1e-12);
    assertEquals(75.0, config.frontRight.turnKP(), 1e-12);
  }

  /**
   * HeadingSpeedsHelper drives a radian-based ProfiledPIDController. The C++ called
   * SetTolerance(1_deg) on a units::radian controller, so the Java equivalent must convert.
   */
  @Test
  void headingToleranceIsRadians() {
    assertEquals(0.017453292519943295, UnitConversions.degreesToRadians(1), kEpsilon);
    assertEquals(Math.PI, UnitConversions.degreesToRadians(180), kEpsilon);
  }

  /**
   * OverVision converts the Limelight camera transform rotation, which WPILib reports in radians,
   * into the degrees that LimelightHelpers expects.
   */
  @Test
  void rotation3dComponentsAreRadians() {
    assertEquals(90.0, UnitConversions.radiansToDegrees(Math.PI / 2), 1e-12);
    assertEquals(-45.0, UnitConversions.radiansToDegrees(-Math.PI / 4), 1e-12);
  }
}
