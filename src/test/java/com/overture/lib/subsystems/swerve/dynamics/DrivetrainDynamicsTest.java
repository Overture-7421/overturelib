// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/** Closed-loop tests through the deepened {@link DrivetrainDynamics} interface. */
class DrivetrainDynamicsTest {
  private static ChassisProfile profile() {
    double tx = UnitConversions.inchesToMeters(11.125);
    double ty = UnitConversions.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(UnitConversions.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .turnGearRatio(287.0 / 11.0)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .turnMotor(DCMotor.getKrakenX44Foc(1))
        .statorCurrentLimitAmps(120.0)
        .supplyCurrentLimitAmps(60.0)
        .build();
  }

  private static DrivetrainDynamics createDynamics(double brakeKS, double brakeKV) {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    Rotation2d[] init = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    return new DrivetrainDynamics(p, kin, 9.4, 55.0, 115.0, brakeKS, brakeKV, init);
  }

  private static SwerveModuleVelocity[] uniformStates(double speedMps) {
    return new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(speedMps, Rotation2d.ZERO),
      new SwerveModuleVelocity(speedMps, Rotation2d.ZERO),
      new SwerveModuleVelocity(speedMps, Rotation2d.ZERO),
      new SwerveModuleVelocity(speedMps, Rotation2d.ZERO)
    };
  }

  @Test
  void closedLoopAntiWindupCapsForwardLeadAndSnapsBackOnImmediateBraking() {
    DrivetrainDynamics dyn = createDynamics(1.5, 0.35);
    double dt = 0.02;
    double t = 1.0;
    ChassisVelocities measured = new ChassisVelocities(0.5, 0.0, 0.0);
    ChassisVelocities desired = new ChassisVelocities(4.0, 0.0, 0.0);
    StepResult last = null;
    for (int i = 0; i < 40; i++) {
      t += dt;
      dyn.observeSensors(
          uniformStates(0.5),
          measured,
          new ChassisAccels(),
          new double[] {40, 40, 40, 40},
          new double[] {15, 15, 15, 15},
          12.2,
          0.0,
          new Translation2d(0.0, 0.0),
          dt,
          t);
      last = dyn.step(desired, measured, Translation2d.ZERO, false, 12.2, dt, t);
    }
    assertTrue(
        last.setpointSpeeds().vx < measured.vx + 0.85,
        "Expected anti-windup to cap forward lead, got " + last.setpointSpeeds().vx);

    t += dt;
    StepResult brakeStep =
        dyn.step(
            new ChassisVelocities(0.0, 0.0, 0.0), measured, Translation2d.ZERO, false, 12.2, dt, t);
    assertTrue(
        brakeStep.setpointSpeeds().vx < measured.vx,
        "Expected braking step to drop below measured speed immediately, got "
            + brakeStep.setpointSpeeds().vx);
  }

  @Test
  void sustainedWallStallCapsSupplyBudgetAt55Amps() {
    DrivetrainDynamics stalled = createDynamics(1.5, 0.35);
    DrivetrainDynamics unstalled = createDynamics(1.5, 0.35);
    stalled.setEstimatedMu(1.5);
    unstalled.setEstimatedMu(1.5);
    double dt = 0.02;
    double t = 1.0;
    ChassisVelocities pinned = new ChassisVelocities(0.24, 0.0, 0.0);
    ChassisVelocities fullCmd = new ChassisVelocities(4.0, 0.0, 0.0);

    for (int i = 0; i < 16; i++) {
      t += dt;
      stalled.step(fullCmd, pinned, Translation2d.ZERO, false, 11.0, dt, t);
    }
    for (int i = 0; i < 4; i++) {
      t += dt;
      unstalled.step(fullCmd, pinned, Translation2d.ZERO, false, 11.0, dt, t);
    }

    t += dt;
    StepResult stallRes = stalled.step(fullCmd, pinned, Translation2d.ZERO, false, 11.0, dt, t);
    StepResult freshRes = unstalled.step(fullCmd, pinned, Translation2d.ZERO, false, 11.0, dt, t);

    assertTrue(
        stallRes.estimatedSupplyCurrentA() <= 55.5,
        "Expected stall supply budget cap <= 55 A, got " + stallRes.estimatedSupplyCurrentA());
    assertTrue(
        stallRes.moduleCommands()[0].feedforwardStatorAmps()
            < freshRes.moduleCommands()[0].feedforwardStatorAmps(),
        "Expected stalled feedforward strictly below unstalled feedforward: stalled="
            + stallRes.moduleCommands()[0].feedforwardStatorAmps()
            + " vs unstalled="
            + freshRes.moduleCommands()[0].feedforwardStatorAmps());
  }

  @Test
  void brakeDragCancellationUsesConfiguredSlot1GainsInsteadOfHardcodedNumbers() {
    DrivetrainDynamics lowDrag = createDynamics(0.0, 0.0);
    DrivetrainDynamics highDrag = createDynamics(4.0, 1.0);
    double dt = 0.02;
    double t = 1.0;
    ChassisVelocities cruising = new ChassisVelocities(3.0, 0.0, 0.0);

    for (int i = 0; i < 30; i++) {
      t += dt;
      double v = Math.min(2.5, i * 0.1);
      ChassisVelocities meas = new ChassisVelocities(v, 0.0, 0.0);
      lowDrag.observeSensors(
          uniformStates(v),
          meas,
          new ChassisAccels(),
          new double[] {40, 40, 40, 40},
          new double[] {15, 15, 15, 15},
          12.2,
          0.0,
          new Translation2d(0.0, 0.0),
          dt,
          t);
      highDrag.observeSensors(
          uniformStates(v),
          meas,
          new ChassisAccels(),
          new double[] {40, 40, 40, 40},
          new double[] {15, 15, 15, 15},
          12.2,
          0.0,
          new Translation2d(0.0, 0.0),
          dt,
          t);
      lowDrag.step(cruising, meas, Translation2d.ZERO, false, 12.2, dt, t);
      highDrag.step(cruising, meas, Translation2d.ZERO, false, 12.2, dt, t);
    }

    t += dt;
    ChassisVelocities meas = new ChassisVelocities(2.50, 0.0, 0.0);
    ChassisVelocities gentleBrake = new ChassisVelocities(2.44, 0.0, 0.0);
    StepResult lowBrake = lowDrag.step(gentleBrake, meas, Translation2d.ZERO, false, 12.2, dt, t);
    StepResult highBrake = highDrag.step(gentleBrake, meas, Translation2d.ZERO, false, 12.2, dt, t);

    double lowAmps = lowBrake.moduleCommands()[0].feedforwardStatorAmps();
    double highAmps = highBrake.moduleCommands()[0].feedforwardStatorAmps();
    assertTrue(lowAmps < -5.0, "Expected braking feedforward, got " + lowAmps);
    assertTrue(
        highAmps < lowAmps - 4.0,
        "Expected higher configured Slot1 drag gains to cancel more drag while braking: high="
            + highAmps
            + " vs low="
            + lowAmps);
  }

  @Test
  void collisionTriggerBlendsSetpointTowardMeasuredAndXModeZerosFeedforward() {
    DrivetrainDynamics dyn = createDynamics(1.5, 0.35);
    double dt = 0.02;
    double t = 2.0;

    dyn.observeSensors(
        uniformStates(1.0),
        new ChassisVelocities(1.0, 0.0, 0.0),
        new ChassisAccels(),
        new double[] {20, 20, 20, 20},
        new double[] {5, 5, 5, 5},
        12.2,
        0.0,
        new Translation2d(2.0 * ChassisProfile.kGravityMps2, 0.0),
        dt,
        t);
    assertTrue(dyn.isColliding(t));

    StepResult xStep =
        dyn.step(
            new ChassisVelocities(2.0, 0.0, 0.0),
            new ChassisVelocities(1.0, 0.0, 0.0),
            Translation2d.ZERO,
            true,
            12.2,
            dt,
            t);
    assertEquals(45.0, xStep.moduleCommands()[0].targetState().angle.getDegrees(), 1e-9);
    assertEquals(-45.0, xStep.moduleCommands()[1].targetState().angle.getDegrees(), 1e-9);
    for (int i = 0; i < 4; i++) {
      assertEquals(0.0, xStep.moduleCommands()[i].targetState().velocity, 1e-9);
      assertEquals(0.0, xStep.moduleCommands()[i].feedforwardStatorAmps(), 1e-9);
    }

    assertFalse(dyn.isColliding(t + 0.5));
  }
}
