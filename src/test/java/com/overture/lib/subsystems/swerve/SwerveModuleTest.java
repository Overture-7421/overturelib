// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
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
    int alertUpdateCalls;

    @Override
    public BaseStatusSignal[] getInputSignals() {
      return new BaseStatusSignal[0];
    }

    @Override
    public void readInputs(Inputs out) {
      out.drivePositionRotations = drivePositionRotations;
      out.driveVelocityRps = driveVelocityRps;
      out.turnAngleRotations = turnAngleRotations;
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
    public void updateConnectionAlerts() {
      alertUpdateCalls++;
    }
  }

  private static SwerveModuleConfig defaultConfig(DriveControlMode mode, boolean useFocDrive) {
    SwerveModuleConfig cfg = new SwerveModuleConfig(4, 3);
    cfg.ModuleName = "Front Left";
    cfg.WheelDiameter = kWheelDiameterM;
    cfg.useFOCDrive = useFocDrive;
    cfg.useFOCTurn = true;
    cfg.driveControlMode = mode;
    cfg.TurnDeadbandDegrees = 0.5;
    return cfg;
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
        new SwerveModule(defaultConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);
    module.readInputs();

    assertEquals(2.5 * kWheelCircumferenceM, module.getPosition().distanceMeters, kEps);
    assertEquals(90.0, module.getPosition().angle.getDegrees(), kEps);
    assertEquals(10.0 * kWheelCircumferenceM, module.getState().speedMetersPerSecond, kEps);
    assertEquals(90.0, module.getState().angle.getDegrees(), kEps);
    assertEquals(6.2, module.getVoltageDrive(), kEps);
    assertEquals(42.0, module.getDriveStatorCurrentAmps(), kEps);
    assertEquals(18.5, module.getDriveSupplyCurrentAmps(), kEps);
  }

  @Test
  void setStateAppliesPassiveZeroVoltBrakeAndTurnDeadbandAtStandstill() {
    FakeModuleIO io = new FakeModuleIO();
    io.turnAngleRotations = 0.0;
    io.driveVelocityRps = 0.0;

    SwerveModule module =
        new SwerveModule(defaultConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);
    module.readInputs();

    module.setState(
        new SwerveModuleState(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.5, 0.0, false);

    assertEquals(TurnMode.ZERO_VOLTS, io.lastTurnMode);
    assertEquals(DriveMode.IDLE_BRAKE, io.lastDriveMode);
  }

  @Test
  void setStateOptimizesReversalNegatesFeedForwardAndAppliesCubicCosineScaling() {
    FakeModuleIO io = new FakeModuleIO();
    io.turnAngleRotations = 0.0; // live azimuth = 0 deg
    io.driveVelocityRps = 1.0;

    SwerveModule module =
        new SwerveModule(defaultConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);
    module.readInputs();

    // Target 150 deg: optimized to -30 deg with negated wheel speed and negated feedforward.
    module.setState(
        new SwerveModuleState(2.0, Rotation2d.fromDegrees(150.0)), Math.PI, 0.0, 20.0, 0.0, false);

    double cos30 = Math.cos(Math.toRadians(30.0));
    double cos3 = cos30 * cos30 * cos30;

    assertTrue(module.isUsingTorqueCurrentControl());
    assertEquals(TurnMode.POSITION, io.lastTurnMode);
    assertEquals(-30.0 / 360.0, io.lastTurnTargetRot, kEps);
    assertEquals(0.5, io.lastTurnVelRps, kEps);
    assertEquals(DriveMode.TORQUE_CURRENT, io.lastDriveMode);
    assertEquals((-2.0 * cos3) / kWheelCircumferenceM, io.lastWheelRps, kEps);
    assertEquals(-20.0 * cos3, io.lastFeedForward, kEps);
  }

  @Test
  void velocityVoltageModeScalesAccelerationWhenKaConfiguredAndForwardsBrakeOverride() {
    SwerveModuleConfig cfg = defaultConfig(DriveControlMode.VELOCITY_VOLTAGE, false);
    cfg.DriveMotorConfig.Slot0.kA = 0.04;
    FakeModuleIO io = new FakeModuleIO();
    io.turnAngleRotations = 0.0;
    io.driveVelocityRps = 2.0;

    SwerveModule module = new SwerveModule(cfg, io);
    module.readInputs();

    module.setState(new SwerveModuleState(3.0, Rotation2d.kZero), 0.0, 4.0, 0.0, 1.5, true);

    assertFalse(module.isUsingTorqueCurrentControl());
    assertEquals(DriveMode.VELOCITY_VOLTAGE, io.lastDriveMode);
    assertEquals(3.0 / kWheelCircumferenceM, io.lastWheelRps, kEps);
    assertEquals(4.0 / kWheelCircumferenceM, io.lastWheelAccelRps2, kEps);
    assertEquals(1.5, io.lastFeedForward, kEps);
    assertFalse(io.lastDriveFoc);
    assertTrue(io.lastBrakeOverride);
  }

  @Test
  void setVoltageDriveStraightHoldsZeroAzimuthAndAppliesOpenLoopVolts() {
    FakeModuleIO io = new FakeModuleIO();
    SwerveModule module =
        new SwerveModule(defaultConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setVoltageDriveStraight(4.5);

    assertEquals(TurnMode.POSITION, io.lastTurnMode);
    assertEquals(0.0, io.lastTurnTargetRot, kEps);
    assertEquals(0.0, io.lastTurnVelRps, kEps);
    assertEquals(DriveMode.OPEN_LOOP_VOLTAGE, io.lastDriveMode);
    assertEquals(4.5, io.lastOpenLoopVolts, kEps);
    assertTrue(io.lastDriveFoc);
  }
}
