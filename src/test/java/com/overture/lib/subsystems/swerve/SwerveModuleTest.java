// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.DriveCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.TurnCommand;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;

/**
 * Direct behavioral tests for {@link SwerveModule} above {@link DrivetrainIO}: azimuth optimization
 * and cosine conditioning, deadband, standstill 0 V brake, bevel drive-steer coupling, SysId
 * command resolution, and TorqueCurrentFOC vs Voltage velocity dispatch.
 */
class SwerveModuleTest {
  private static final double kEps = 1e-6;
  private static final double kWheelDiameterM = 0.1016;
  private static final double kWheelCircumferenceM = Math.PI * kWheelDiameterM;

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
  void resolveClosedLoopAppliesPassiveZeroVoltBrakeAndTurnDeadbandAtStandstill() {
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true));

    ModuleActuatorCommand out =
        module.resolveClosedLoop(
            new ModuleCommand(
                new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.5, 0.0),
            false);

    assertTrue(out.turn() instanceof TurnCommand.ZeroVolts);
    assertTrue(out.drive() instanceof DriveCommand.IdleBrake);
  }

  @Test
  void resolveClosedLoopOptimizesReversalNegatesFeedForwardAndDispatchesTorqueCurrent() {
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true));
    module.updateMeasuredState(
        new SwerveModuleVelocity(1.0 * kWheelCircumferenceM, Rotation2d.ZERO), 0.0);

    ModuleActuatorCommand out =
        module.resolveClosedLoop(
            new ModuleCommand(
                new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(150.0)),
                Math.PI,
                0.0,
                20.0,
                0.0),
            false);

    double cos30 = Math.cos(Math.toRadians(30.0));
    double cos3 = cos30 * cos30 * cos30;

    assertTrue(module.usesTorqueCurrentControl());
    TurnCommand.Position turn = (TurnCommand.Position) out.turn();
    assertEquals(-30.0 / 360.0, turn.targetRotations(), kEps);
    assertEquals(0.5, turn.velocityRps(), kEps);
    DriveCommand.VelocityTorqueCurrent drive = (DriveCommand.VelocityTorqueCurrent) out.drive();
    assertEquals((-2.0 * cos3) / kWheelCircumferenceM, drive.wheelRps(), kEps);
    assertEquals(-20.0 * cos3, drive.feedForwardAmps(), kEps);
  }

  @Test
  void velocityVoltageModeForwardsFeedforwardAndBrakeOverride() {
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.VELOCITY_VOLTAGE, false));
    module.updateMeasuredState(
        new SwerveModuleVelocity(2.0 * kWheelCircumferenceM, Rotation2d.ZERO), 0.0);

    ModuleActuatorCommand out =
        module.resolveClosedLoop(
            new ModuleCommand(new SwerveModuleVelocity(3.0, Rotation2d.ZERO), 0.0, 4.0, 0.0, 1.5),
            true);

    assertFalse(module.usesTorqueCurrentControl());
    DriveCommand.VelocityVoltage drive = (DriveCommand.VelocityVoltage) out.drive();
    assertEquals(3.0 / kWheelCircumferenceM, drive.wheelRps(), kEps);
    assertEquals(1.5, drive.feedForwardVolts(), kEps);
    assertFalse(drive.enableFoc());
    assertTrue(drive.brakeOverride());
  }

  @Test
  void resolveDriveSysIdHoldsZeroAzimuthAndAppliesOpenLoopVolts() {
    SwerveModule module =
        new SwerveModule(resolvedConfig(DriveControlMode.PREFER_TORQUE_CURRENT_FOC, true));

    ModuleActuatorCommand out = module.resolveDriveSysId(4.5);

    TurnCommand.Position turn = (TurnCommand.Position) out.turn();
    assertEquals(0.0, turn.targetRotations(), kEps);
    assertEquals(0.0, turn.velocityRps(), kEps);
    DriveCommand.OpenLoopVoltage drive = (DriveCommand.OpenLoopVoltage) out.drive();
    assertEquals(4.5, drive.volts(), kEps);
    assertTrue(drive.enableFoc());
  }

  @Test
  void couplingGearRatioCancelsSteerInducedDrivePositionAndVelocity() {
    double driveGear = 7.03;
    double coupleRatio = 3.57142857;
    // Pure azimuth rotation of 0.5 rot at 2.0 rps with zero actual wheel travel.
    double rawDriveRot = 0.5 * coupleRatio / driveGear;
    double rawDriveRps = 2.0 * coupleRatio / driveGear;
    assertEquals(
        0.0,
        DriveSteerCouplingMath.uncoupledWheelRotations(rawDriveRot, 0.5, coupleRatio, driveGear),
        1e-9);
    assertEquals(
        0.0,
        DriveSteerCouplingMath.uncoupledWheelRps(rawDriveRps, 2.0, coupleRatio, driveGear),
        1e-9);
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
      SwerveModule module = new SwerveModule(cfg.frontLeft);
      module.updateMeasuredState(
          new SwerveModuleVelocity(targetSpeedMps, Rotation2d.ZERO), turnRps);

      ModuleActuatorCommand out =
          module.resolveClosedLoop(
              new ModuleCommand(
                  new SwerveModuleVelocity(targetSpeedMps, Rotation2d.ZERO), 0.0, 0.0, 10.0, 1.0),
              false);

      if (mode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC) {
        DriveCommand.VelocityTorqueCurrent drive = (DriveCommand.VelocityTorqueCurrent) out.drive();
        assertEquals(targetWheelRps + coupleOffsetRps, drive.wheelRps(), kEps);
        assertEquals(10.0, drive.feedForwardAmps(), kEps);
      } else {
        DriveCommand.VelocityVoltage drive = (DriveCommand.VelocityVoltage) out.drive();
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
    SwerveModule module = new SwerveModule(cfg.frontLeft);

    // At standstill with zero azimuth rate, passive 0 V IdleBrake stays active.
    ModuleCommand lockXTarget =
        new ModuleCommand(
            new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(45.0)), 0.0, 0.0, 0.0, 0.0);
    assertTrue(
        module.resolveClosedLoop(lockXTarget, true).drive() instanceof DriveCommand.IdleBrake);

    // Once the high-rate sampler reports rapid azimuth slewing, drive tracks coupled rotor speed
    // instead of shorting at 0 V brake (which would shimmy the wheel and fight steering).
    module.updateMeasuredState(new SwerveModuleVelocity(0.0, Rotation2d.ZERO), -2.5);
    DriveCommand.VelocityTorqueCurrent slewingDrive =
        (DriveCommand.VelocityTorqueCurrent) module.resolveClosedLoop(lockXTarget, true).drive();
    assertEquals(-2.5 * coupleRatio / driveGear, slewingDrive.wheelRps(), kEps);
    assertEquals(0.0, slewingDrive.feedForwardAmps(), kEps);

    // High-rate azimuth updates immediately refresh the angle used by optimization so 100 Hz
    // mid-ticks never optimize against stale 50 Hz angles.
    module.updateMeasuredState(new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(175.0)), 0.0);
    ModuleCommand reverseTarget =
        new ModuleCommand(
            new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(0.0)), 0.0, 0.0, 0.0, 0.0);
    ModuleActuatorCommand revOut = module.resolveClosedLoop(reverseTarget, false);
    TurnCommand.Position turnPos = (TurnCommand.Position) revOut.turn();
    assertEquals(0.5, turnPos.targetRotations(), 0.01);
    DriveCommand.VelocityTorqueCurrent reversedDrive =
        (DriveCommand.VelocityTorqueCurrent) revOut.drive();
    assertTrue(
        reversedDrive.wheelRps() < 0.0,
        "Expected negative wheel speed after optimizing against 250 Hz 175-deg angle");

    // Once steering settles back near zero, IdleBrake re-engages cleanly.
    module.updateMeasuredState(new SwerveModuleVelocity(0.0, Rotation2d.ZERO), 0.01);
    assertTrue(
        module.resolveClosedLoop(lockXTarget, true).drive() instanceof DriveCommand.IdleBrake);
  }
}
