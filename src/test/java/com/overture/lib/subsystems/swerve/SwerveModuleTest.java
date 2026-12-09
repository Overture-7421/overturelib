// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

/**
 * Direct behavioral tests for {@link SwerveModule} across the {@link SwerveModuleIO} seam: wheel
 * scaling, azimuth optimization and cosine conditioning, deadband, standstill 0 V brake, and
 * TorqueCurrentFOC vs Voltage velocity dispatch.
 */
class SwerveModuleTest {
  private static final double kEps = 1e-6;
  private static final double kWheelDiameterM = 0.1016;
  private static final double kWheelCircumferenceM = Math.PI * kWheelDiameterM;

  private enum TurnMode {
    NONE,
    ZERO_VOLTS,
    POSITION
  }

  private enum DriveMode {
    NONE,
    IDLE_BRAKE,
    TORQUE_CURRENT,
    VELOCITY_VOLTAGE,
    OPEN_LOOP_VOLTAGE
  }

  private static final class FakeModuleIO implements SwerveModuleIO {
    double drivePositionRotations;
    double driveVelocityRps;
    double turnAngleRotations;
    double turnVelocityRps;
    double driveVoltageV;
    double driveFeedForward;
    double driveStatorCurrentA;
    double driveSupplyCurrentA;

    TurnMode lastTurnMode = TurnMode.NONE;
    double lastTurnTargetRot;
    double lastTurnVelRps;
    boolean lastTurnFoc;

    DriveMode lastDriveMode = DriveMode.NONE;
    double lastWheelRps;
    double lastWheelAccelRps2;
    double lastFeedForward;
    double lastOpenLoopVolts;
    boolean lastDriveFoc;
    boolean lastBrakeOverride;

    @Override
    public BaseStatusSignal[] getInputSignals() {
      return new BaseStatusSignal[0];
    }

    @Override
    public void readInputs(Inputs out) {
      out.drivePositionRotations = drivePositionRotations;
      out.driveVelocityRps = driveVelocityRps;
      out.turnAngleRotations = turnAngleRotations;
      out.turnVelocityRps = turnVelocityRps;
      out.driveVoltageV = driveVoltageV;
      out.driveFeedForward = driveFeedForward;
      out.driveStatorCurrentA = driveStatorCurrentA;
      out.driveSupplyCurrentA = driveSupplyCurrentA;
    }

    @Override
    public void setTurnZeroVolts() {
      lastTurnMode = TurnMode.ZERO_VOLTS;
    }

    @Override
    public void setTurnPosition(double targetRotations, double velocityRps, boolean enableFoc) {
      lastTurnMode = TurnMode.POSITION;
      lastTurnTargetRot = targetRotations;
      lastTurnVelRps = velocityRps;
      lastTurnFoc = enableFoc;
    }

    @Override
    public void setDriveIdleBrake() {
      lastDriveMode = DriveMode.IDLE_BRAKE;
    }

    @Override
    public void setDriveVelocityTorqueCurrent(double wheelRps, double feedForwardAmps) {
      lastDriveMode = DriveMode.TORQUE_CURRENT;
      lastWheelRps = wheelRps;
      lastFeedForward = feedForwardAmps;
    }

    @Override
    public void setDriveVelocityVoltage(
        double wheelRps,
        double wheelAccelRps2,
        double feedForwardVolts,
        boolean enableFoc,
        boolean brakeOverride) {
      lastDriveMode = DriveMode.VELOCITY_VOLTAGE;
      lastWheelRps = wheelRps;
      lastWheelAccelRps2 = wheelAccelRps2;
      lastFeedForward = feedForwardVolts;
      lastDriveFoc = enableFoc;
      lastBrakeOverride = brakeOverride;
    }

    @Override
    public void setDriveVoltage(double volts, boolean enableFoc) {
      lastDriveMode = DriveMode.OPEN_LOOP_VOLTAGE;
      lastOpenLoopVolts = volts;
      lastDriveFoc = enableFoc;
    }

    @Override
    public void updateConnectionAlerts() {}
  }

  private static ResolvedModuleConfig resolvedConfig(DriveControlMode mode, boolean useFocDrive) {
    SwerveChassisConfig chassis =
        SwerveChassisConfig.builder()
            .pigeonId(13)
            .moduleGeometryMeters(0.56, 0.55)
            .drivetrain(DCMotor.getKrakenX60Foc(1), 7.03, 26.0, kWheelDiameterM)
            .massKg(65.0)
            .useFOC(useFocDrive, true)
            .driveControlMode(mode)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                new ModuleWiring("Back Right", 6, 5, 10, 0.0))
            .build();
    return chassis.frontLeft;
  }

  @Test
  void readInputsScalesWheelRotationsAndVelocityByCircumference() {
    FakeModuleIO io = new FakeModuleIO();
    io.drivePositionRotations = 2.5;
    io.driveVelocityRps = 10.0;
    io.turnAngleRotations = 0.25;
    io.driveVoltageV = 6.2;
    io.driveStatorCurrentA = 42.0;
    io.driveSupplyCurrentA = 18.5;

    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    SwerveModulePosition pos = new SwerveModulePosition();
    SwerveModuleState vel = new SwerveModuleState();
    module.copyPositionInto(pos);
    module.copyStateInto(vel);

    assertEquals(2.5 * kWheelCircumferenceM, pos.distanceMeters, kEps);
    assertEquals(90.0, pos.angle.getDegrees(), kEps);
    assertEquals(10.0 * kWheelCircumferenceM, vel.speedMetersPerSecond, kEps);
    assertEquals(90.0, vel.angle.getDegrees(), kEps);
    assertEquals(6.2, module.getVoltageDrive(), kEps);
    assertEquals(42.0, module.getDriveStatorCurrentAmps(), kEps);
    assertEquals(18.5, module.getDriveSupplyCurrentAmps(), kEps);
  }

  @Test
  void setCommandAppliesPassiveZeroVoltBrakeAndTurnDeadbandAtStandstill() {
    FakeModuleIO io = new FakeModuleIO();
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setCommand(
        new ModuleCommand(
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.5, 0.0),
        false);

    assertEquals(TurnMode.ZERO_VOLTS, io.lastTurnMode);
    assertEquals(DriveMode.IDLE_BRAKE, io.lastDriveMode);
  }

  @Test
  void setCommandOptimizesReversalNegatesFeedForwardAndDispatchesTorqueCurrent() {
    FakeModuleIO io = new FakeModuleIO();
    io.driveVelocityRps = 1.0;
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setCommand(
        new ModuleCommand(
            new SwerveModuleState(2.0, Rotation2d.fromDegrees(150.0)), Math.PI, 0.0, 20.0, 0.0),
        false);

    double cos30 = Math.cos(Math.toRadians(30.0));
    double cos3 = cos30 * cos30 * cos30;

    assertTrue(module.usesTorqueCurrentControl());
    assertEquals(TurnMode.POSITION, io.lastTurnMode);
    assertEquals(-30.0 / 360.0, io.lastTurnTargetRot, kEps);
    assertEquals(0.5, io.lastTurnVelRps, kEps);
    assertEquals(DriveMode.TORQUE_CURRENT, io.lastDriveMode);
    assertEquals((-2.0 * cos3) / kWheelCircumferenceM, io.lastWheelRps, kEps);
    assertEquals(-20.0 * cos3, io.lastFeedForward, kEps);
  }

  @Test
  void velocityVoltageModeForwardsFeedforwardAndBrakeOverride() {
    FakeModuleIO io = new FakeModuleIO();
    io.driveVelocityRps = 2.0;
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.VELOCITY_VOLTAGE, false), io);

    module.setCommand(
        new ModuleCommand(new SwerveModuleState(3.0, Rotation2d.kZero), 0.0, 4.0, 0.0, 1.5), true);

    assertFalse(module.usesTorqueCurrentControl());
    assertEquals(DriveMode.VELOCITY_VOLTAGE, io.lastDriveMode);
    assertEquals(3.0 / kWheelCircumferenceM, io.lastWheelRps, kEps);
    assertEquals(1.5, io.lastFeedForward, kEps);
    assertFalse(io.lastDriveFoc);
    assertTrue(io.lastBrakeOverride);
  }

  @Test
  void setVoltageDriveStraightHoldsZeroAzimuthAndAppliesOpenLoopVolts() {
    FakeModuleIO io = new FakeModuleIO();
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setVoltageDriveStraight(4.5);

    assertEquals(TurnMode.POSITION, io.lastTurnMode);
    assertEquals(0.0, io.lastTurnTargetRot, kEps);
    assertEquals(0.0, io.lastTurnVelRps, kEps);
    assertEquals(DriveMode.OPEN_LOOP_VOLTAGE, io.lastDriveMode);
    assertEquals(4.5, io.lastOpenLoopVolts, kEps);
    assertTrue(io.lastDriveFoc);
  }

  @Test
  void couplingGearRatioCancelsSteerInducedDrivePositionAndVelocity() {
    double driveGear = 7.03;
    double coupleRatio = 3.57142857;
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .pigeonId(13)
            .moduleGeometryMeters(0.56, 0.55)
            .drivetrain(DCMotor.getKrakenX60Foc(1), driveGear, 26.09, kWheelDiameterM)
            .couplingGearRatio(coupleRatio)
            .modules(
                new ModuleWiring("FL", 1, 2, 3, 0.0),
                new ModuleWiring("FR", 4, 5, 6, 0.0),
                new ModuleWiring("BL", 7, 8, 9, 0.0),
                new ModuleWiring("BR", 10, 11, 12, 0.0))
            .build();
    FakeModuleIO io = new FakeModuleIO();
    SwerveModule module = new SwerveModule(cfg.frontLeft, io);

    // Pure azimuth rotation of 0.5 rot at 2.0 rps with zero actual wheel travel.
    io.turnAngleRotations = 0.5;
    io.turnVelocityRps = 2.0;
    io.drivePositionRotations = 0.5 * coupleRatio / driveGear;
    io.driveVelocityRps = 2.0 * coupleRatio / driveGear;
    module.readInputs();

    SwerveModulePosition pos = new SwerveModulePosition();
    SwerveModuleState state = new SwerveModuleState();
    module.copyPositionInto(pos);
    module.copyStateInto(state);
    assertEquals(0.0, pos.distanceMeters, 1e-9);
    assertEquals(0.0, state.speedMetersPerSecond, 1e-9);
    assertEquals(180.0, pos.angle.getDegrees(), 1e-9);
  }
}
