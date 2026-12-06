// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.Test;

/** Closed-loop tests through the deepened {@link DrivetrainDynamics} interface. */
class DrivetrainDynamicsTest {
  private static ChassisProfile profile() {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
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
    Rotation2d[] init = {Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero};
    return new DrivetrainDynamics(p, kin, 9.4, 55.0, 115.0, brakeKS, brakeKV, init);
  }

  private static SwerveModuleState[] uniformStates(double speedMps) {
    return new SwerveModuleState[] {
      new SwerveModuleState(speedMps, Rotation2d.kZero),
      new SwerveModuleState(speedMps, Rotation2d.kZero),
      new SwerveModuleState(speedMps, Rotation2d.kZero),
      new SwerveModuleState(speedMps, Rotation2d.kZero)
    };
  }

  @Test
  void closedLoopAntiWindupCapsForwardLeadAndSnapsBackOnImmediateBraking() {
    DrivetrainDynamics dyn = createDynamics(1.5, 0.35);
    double dt = 0.02;
    double t = 1.0;
    // Robot is held at 0.5 m/s while driver demands 4.0 m/s: setpoint must never wind up > ~0.75 m/s
    // ahead of measured speed.
    ChassisSpeeds measured = new ChassisSpeeds(0.5, 0.0, 0.0);
    ChassisSpeeds desired = new ChassisSpeeds(4.0, 0.0, 0.0);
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
      last = dyn.step(desired, measured, Translation2d.kZero, false, 12.2, dt, t);
    }
    assertTrue(
        last.setpointSpeeds().vxMetersPerSecond < measured.vxMetersPerSecond + 0.85,
        "Expected anti-windup to cap forward lead, got " + last.setpointSpeeds().vxMetersPerSecond);

    // Release stick to 0.0 m/s: phantom forward lead must snap out immediately so setpoint drops
    // below measured speed on the very first braking tick.
    t += dt;
    StepResult brakeStep =
        dyn.step(new ChassisSpeeds(0.0, 0.0, 0.0), measured, Translation2d.kZero, false, 12.2, dt, t);
    assertTrue(
        brakeStep.setpointSpeeds().vxMetersPerSecond < measured.vxMetersPerSecond,
        "Expected braking step to drop below measured speed immediately, got "
            + brakeStep.setpointSpeeds().vxMetersPerSecond);
  }

  @Test
  void sustainedWallStallCapsSupplyBudgetAt55Amps() {
    DrivetrainDynamics stalled = createDynamics(1.5, 0.35);
    DrivetrainDynamics unstalled = createDynamics(1.5, 0.35);
    stalled.setEstimatedMu(1.5);
    unstalled.setEstimatedMu(1.5);
    double dt = 0.02;
    double t = 1.0;
    ChassisSpeeds pinned = new ChassisSpeeds(0.24, 0.0, 0.0);
    ChassisSpeeds fullCmd = new ChassisSpeeds(4.0, 0.0, 0.0);

    // Pin `stalled` against a wall for 0.30 s (> 0.25 s trigger).
    for (int i = 0; i < 16; i++) {
      t += dt;
      stalled.step(fullCmd, pinned, Translation2d.kZero, false, 11.0, dt, t);
    }
    // Bring `unstalled` to the exact same setpoint lead in 4 ticks (< 0.25 s trigger).
    for (int i = 0; i < 4; i++) {
      t += dt;
      unstalled.step(fullCmd, pinned, Translation2d.kZero, false, 11.0, dt, t);
    }

    t += dt;
    StepResult stallRes = stalled.step(fullCmd, pinned, Translation2d.kZero, false, 11.0, dt, t);
    StepResult freshRes = unstalled.step(fullCmd, pinned, Translation2d.kZero, false, 11.0, dt, t);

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
    ChassisSpeeds cruising = new ChassisSpeeds(3.0, 0.0, 0.0);

    // Ramp both instances up to ~2.5 m/s cleanly.
    for (int i = 0; i < 30; i++) {
      t += dt;
      double v = Math.min(2.5, i * 0.1);
      ChassisSpeeds meas = new ChassisSpeeds(v, 0.0, 0.0);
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
      lowDrag.step(cruising, meas, Translation2d.kZero, false, 12.2, dt, t);
      highDrag.step(cruising, meas, Translation2d.kZero, false, 12.2, dt, t);
    }

    // Command gentle braking (-3 m/s^2, i.e. 2.50 -> 2.44 m/s in 20 ms) well below the grip ceiling:
    // highDrag must subtract a larger negative drag-cancellation current than lowDrag.
    t += dt;
    ChassisSpeeds meas = new ChassisSpeeds(2.50, 0.0, 0.0);
    ChassisSpeeds gentleBrake = new ChassisSpeeds(2.44, 0.0, 0.0);
    StepResult lowBrake = lowDrag.step(gentleBrake, meas, Translation2d.kZero, false, 12.2, dt, t);
    StepResult highBrake = highDrag.step(gentleBrake, meas, Translation2d.kZero, false, 12.2, dt, t);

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

    // 2.0 g impact triggers collision flag.
    dyn.observeSensors(
        uniformStates(1.0),
        new ChassisSpeeds(1.0, 0.0, 0.0),
        new ChassisAccels(),
        new double[] {20, 20, 20, 20},
        new double[] {5, 5, 5, 5},
        12.2,
        0.0,
        new Translation2d(2.0 * ChassisProfile.kGravityMps2, 0.0),
        dt,
        t);
    assertTrue(dyn.isColliding(t));

    // X-mode locks diagonal angles with zero wheel speed and zero feedforward.
    StepResult xStep =
        dyn.step(
            new ChassisSpeeds(2.0, 0.0, 0.0),
            new ChassisSpeeds(1.0, 0.0, 0.0),
            Translation2d.kZero,
            true,
            12.2,
            dt,
            t);
    assertEquals(45.0, xStep.moduleCommands()[0].targetState().angle.getDegrees(), 1e-9);
    assertEquals(-45.0, xStep.moduleCommands()[1].targetState().angle.getDegrees(), 1e-9);
    for (int i = 0; i < 4; i++) {
      assertEquals(0.0, xStep.moduleCommands()[i].targetState().speedMetersPerSecond, 1e-9);
      assertEquals(0.0, xStep.moduleCommands()[i].feedforwardStatorAmps(), 1e-9);
    }

    assertFalse(dyn.isColliding(t + 0.5));
  }
}
