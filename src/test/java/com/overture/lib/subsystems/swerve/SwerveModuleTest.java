// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.WheelTarget;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.DriveCommand;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.TurnCommand;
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

  private static final class FakeModuleIO implements SwerveModuleIO {
    double drivePositionRotations;
    double driveVelocityRps;
    double turnAngleRotations;
    double turnVelocityRps;
    double driveVoltageV;
    double driveFeedForward;
    double driveStatorCurrentA;
    double driveSupplyCurrentA;

    ModuleActuatorCommand lastCommand;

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
    public void applyCommand(ModuleActuatorCommand command) {
      lastCommand = command;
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
        new WheelTarget(
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.5, 0.0),
        false);

    assertTrue(io.lastCommand.turn() instanceof TurnCommand.ZeroVolts);
    assertTrue(io.lastCommand.drive() instanceof DriveCommand.IdleBrake);
  }

  @Test
  void setCommandOptimizesReversalNegatesFeedForwardAndDispatchesTorqueCurrent() {
    FakeModuleIO io = new FakeModuleIO();
    io.driveVelocityRps = 1.0;
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setCommand(
        new WheelTarget(
            new SwerveModuleState(2.0, Rotation2d.fromDegrees(150.0)), Math.PI, 0.0, 20.0, 0.0),
        false);

    double cos30 = Math.cos(Math.toRadians(30.0));
    double cos3 = cos30 * cos30 * cos30;

    assertTrue(module.usesTorqueCurrentControl());
    TurnCommand.Position turn = (TurnCommand.Position) io.lastCommand.turn();
    assertEquals(-30.0 / 360.0, turn.targetRotations(), kEps);
    assertEquals(0.5, turn.velocityRps(), kEps);
    DriveCommand.VelocityTorqueCurrent drive =
        (DriveCommand.VelocityTorqueCurrent) io.lastCommand.drive();
    assertEquals((-2.0 * cos3) / kWheelCircumferenceM, drive.wheelRps(), kEps);
    assertEquals(-20.0 * cos3, drive.feedForwardAmps(), kEps);
  }

  @Test
  void velocityVoltageModeForwardsFeedforwardAndBrakeOverride() {
    FakeModuleIO io = new FakeModuleIO();
    io.driveVelocityRps = 2.0;
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.VELOCITY_VOLTAGE, false), io);

    module.setCommand(
        new WheelTarget(new SwerveModuleState(3.0, Rotation2d.kZero), 0.0, 4.0, 0.0, 1.5), true);

    assertFalse(module.usesTorqueCurrentControl());
    DriveCommand.VelocityVoltage drive = (DriveCommand.VelocityVoltage) io.lastCommand.drive();
    assertEquals(3.0 / kWheelCircumferenceM, drive.wheelRps(), kEps);
    assertEquals(1.5, drive.feedForwardVolts(), kEps);
    assertFalse(drive.enableFoc());
    assertTrue(drive.brakeOverride());
  }

  @Test
  void setVoltageDriveStraightHoldsZeroAzimuthAndAppliesOpenLoopVolts() {
    FakeModuleIO io = new FakeModuleIO();
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true), io);

    module.setVoltageDriveStraight(4.5);

    TurnCommand.Position turn = (TurnCommand.Position) io.lastCommand.turn();
    assertEquals(0.0, turn.targetRotations(), kEps);
    assertEquals(0.0, turn.velocityRps(), kEps);
    DriveCommand.OpenLoopVoltage drive = (DriveCommand.OpenLoopVoltage) io.lastCommand.drive();
    assertEquals(4.5, drive.volts(), kEps);
    assertTrue(drive.enableFoc());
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

  @Test
  void couplingGearRatioCompensatesClosedLoopDriveCommandsInBothControlModes() {
    double driveGear = 7.03;
    double coupleRatio = 4.5;
    double turnRps = 2.0;
    double coupleOffsetRps = turnRps * coupleRatio / driveGear;
    double targetSpeedMps = 2.5;
    double targetWheelRps = targetSpeedMps / kWheelCircumferenceM;

    for (DriveControlMode mode :
        new DriveControlMode[] {
          DriveControlMode.PREFER_TORQUE_CURRENT_FOC, DriveControlMode.VELOCITY_VOLTAGE
        }) {
      SwerveChassisConfig cfg =
          SwerveChassisConfig.builder()
              .pigeonId(13)
              .moduleGeometryMeters(0.56, 0.55)
              .drivetrain(DCMotor.getKrakenX60Foc(1), driveGear, 26.09, kWheelDiameterM)
              .couplingGearRatio(coupleRatio)
              .driveControlMode(mode)
              .modules(
                  new ModuleWiring("FL", 1, 2, 3, 0.0),
                  new ModuleWiring("FR", 4, 5, 6, 0.0),
                  new ModuleWiring("BL", 7, 8, 9, 0.0),
                  new ModuleWiring("BR", 10, 11, 12, 0.0))
              .build();
      FakeModuleIO io = new FakeModuleIO();
      io.turnVelocityRps = turnRps;
      io.driveVelocityRps = targetWheelRps + coupleOffsetRps;
      SwerveModule module = new SwerveModule(cfg.frontLeft, io);

      module.setCommand(
          new WheelTarget(
              new SwerveModuleState(targetSpeedMps, Rotation2d.kZero), 0.0, 0.0, 10.0, 1.0),
          false);

      if (mode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC) {
        DriveCommand.VelocityTorqueCurrent drive =
            (DriveCommand.VelocityTorqueCurrent) io.lastCommand.drive();
        assertEquals(targetWheelRps + coupleOffsetRps, drive.wheelRps(), kEps);
        assertEquals(10.0, drive.feedForwardAmps(), kEps);
      } else {
        DriveCommand.VelocityVoltage drive = (DriveCommand.VelocityVoltage) io.lastCommand.drive();
        assertEquals(targetWheelRps + coupleOffsetRps, drive.wheelRps(), kEps);
        assertEquals(1.0, drive.feedForwardVolts(), kEps);
      }

      // Exact inverse check against sensor uncoupling math.
      assertEquals(
          targetWheelRps,
          DriveSteerCouplingMath.uncoupledWheelRps(
              DriveSteerCouplingMath.coupledWheelRps(
                  targetWheelRps, turnRps, coupleRatio, driveGear),
              turnRps,
              coupleRatio,
              driveGear),
          1e-12);
    }
  }

  @Test
  void couplingGearRatioOverridesStandstillIdleBrakeWhileSteeringAndUsesHighRateTurnVelocity() {
    double driveGear = 7.03;
    double coupleRatio = 4.5;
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

    // At standstill with zero azimuth rate, passive 0 V IdleBrake stays active.
    WheelTarget lockXTarget =
        new WheelTarget(
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(45.0)), 0.0, 0.0, 0.0, 0.0);
    module.setCommand(lockXTarget, true);
    assertTrue(io.lastCommand.drive() instanceof DriveCommand.IdleBrake);

    // Once the high-rate sampler reports rapid azimuth slewing, drive tracks coupled rotor speed
    // instead of shorting at 0 V brake (which would shimmy the wheel and fight steering).
    module.updateMeasuredState(new SwerveModuleState(0.0, Rotation2d.kZero), -2.5);
    module.setCommand(lockXTarget, true);
    DriveCommand.VelocityTorqueCurrent slewingDrive =
        (DriveCommand.VelocityTorqueCurrent) io.lastCommand.drive();
    assertEquals(-2.5 * coupleRatio / driveGear, slewingDrive.wheelRps(), kEps);
    assertEquals(0.0, slewingDrive.feedForwardAmps(), kEps);

    // High-rate azimuth updates immediately refresh the angle used by setCommand optimization so
    // 100 Hz mid-ticks never optimize against stale 50 Hz angles.
    module.updateMeasuredState(new SwerveModuleState(0.0, Rotation2d.fromDegrees(175.0)), 0.0);
    WheelTarget reverseTarget =
        new WheelTarget(
            new SwerveModuleState(2.0, Rotation2d.fromDegrees(0.0)), 0.0, 0.0, 0.0, 0.0);
    module.setCommand(reverseTarget, false);
    TurnCommand.Position turnPos = (TurnCommand.Position) io.lastCommand.turn();
    assertEquals(0.5, turnPos.targetRotations(), 0.01);
    DriveCommand.VelocityTorqueCurrent reversedDrive =
        (DriveCommand.VelocityTorqueCurrent) io.lastCommand.drive();
    assertTrue(
        reversedDrive.wheelRps() < 0.0,
        "Expected negative wheel speed after optimizing against 250 Hz 175-deg angle");

    // Once steering settles back near zero, IdleBrake re-engages cleanly.
    module.updateMeasuredState(new SwerveModuleState(0.0, Rotation2d.kZero), 0.01);
    module.setCommand(lockXTarget, true);
    assertTrue(io.lastCommand.drive() instanceof DriveCommand.IdleBrake);
  }
}
