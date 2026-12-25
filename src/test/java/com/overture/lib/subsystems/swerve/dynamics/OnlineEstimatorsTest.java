// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

class OnlineEstimatorsTest {
  private static ChassisProfile profile() {
    double tx = UnitConversions.inchesToMeters(11.125);
    double ty = UnitConversions.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.0)
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(UnitConversions.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .build();
  }

  @Test
  void gripEstimatorAdaptsDownOnSlipAndRecoversOnHighGrip() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    // Single-wheel spin-up trims FL via TCS while leaving global mu at defaultCoF.
    SwerveModuleVelocity[] oneWheelSlip = {
      new SwerveModuleVelocity(3.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO)
    };
    double[] slipCurrents = {40.0, 40.0, 40.0, 40.0};
    for (int i = 0; i < 15; i++) {
      est.update(oneWheelSlip, slipCurrents, 0.0, 6.0, 0.02);
    }
    assertTrue(est.getWheelGripScale()[0] < 0.85, "Expected TCS trim on slipping FL wheel");
    assertTrue(
        Math.abs(est.getEstimatedMu() - p.defaultCoF()) < 1e-9,
        "1-wheel slip must not lower global mu: " + est.getEstimatedMu());

    // Symmetric 4-wheel straight-line slip lowers global mu.
    double[] highCurrents = {95.0, 95.0, 95.0, 95.0};
    for (int i = 0; i < 15; i++) {
      double v = 1.5 + 0.16 * i;
      SwerveModuleVelocity[] mods = uniform(v);
      est.update(mods, highCurrents, 0.0, 2.0, 0.02);
    }
    assertTrue(est.getEstimatedMu() < 0.85, "Expected mu to drop on slip: " + est.getEstimatedMu());

    // Clean high-grip acceleration (1.1 g) recovers global mu and TCS trim upward.
    SwerveModuleVelocity[] cleanStates = uniform(2.5);
    double[] recoverCurrents = {70.0, 70.0, 70.0, 70.0};
    for (int i = 0; i < 80; i++) {
      est.update(cleanStates, recoverCurrents, 0.0, 10.5, 0.02);
    }
    assertTrue(est.getEstimatedMu() > 0.95, "Expected mu to recover: " + est.getEstimatedMu());
    assertTrue(est.getWheelGripScale()[0] > 0.98, "Expected TCS trim to recover");
  }

  @Test
  void gripEstimatorHoldsWithoutImuAndDropsOnAsymmetricFourWheelBurnout() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    est.setEstimatedMu(0.85);

    // Without finite IMU accel, global mu holds steady during slip and clean accel (TCS stays on).
    SwerveModuleVelocity[] oneWheelSlip = {
      new SwerveModuleVelocity(3.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO)
    };
    double[] slipCurrents = {40.0, 40.0, 40.0, 40.0};
    for (int i = 0; i < 15; i++) {
      est.update(oneWheelSlip, slipCurrents, 0.0, Double.NaN, 0.02);
    }
    assertTrue(est.getWheelGripScale()[0] < 0.85, "Expected TCS trim even without IMU");
    assertTrue(Math.abs(est.getEstimatedMu() - 0.85) < 1e-9, "No-IMU slip must hold global mu");
    SwerveModuleVelocity[] cleanStates = uniform(2.5);
    double[] highCurrents = {95.0, 95.0, 95.0, 95.0};
    for (int i = 0; i < 40; i++) {
      est.update(cleanStates, highCurrents, 0.0, Double.NaN, 0.02);
    }
    assertTrue(Math.abs(est.getEstimatedMu() - 0.85) < 1e-9, "No-IMU accel must hold global mu");

    // 4-wheel straight-line burnout with FL spinning even faster still drops global mu.
    est.resetEstimatedMu();
    assertTrue(Math.abs(est.getEstimatedMu() - p.defaultCoF()) < 1e-9);
    for (int i = 0; i < 15; i++) {
      double v = 1.5 + 0.16 * i;
      SwerveModuleVelocity[] burnout = {
        new SwerveModuleVelocity(v + 1.0, Rotation2d.ZERO),
        new SwerveModuleVelocity(v, Rotation2d.ZERO),
        new SwerveModuleVelocity(v, Rotation2d.ZERO),
        new SwerveModuleVelocity(v, Rotation2d.ZERO)
      };
      est.update(burnout, highCurrents, 0.0, 2.0, 0.02);
    }
    assertTrue(est.isAnyWheelSlipping(), "Expected FL slip flag during asymmetric burnout");
    assertTrue(
        est.getEstimatedMu() < 0.85,
        "Asymmetric 4-wheel burnout must still drop global mu: " + est.getEstimatedMu());
    est.resetEstimatedMu();
    assertTrue(Math.abs(est.getEstimatedMu() - p.defaultCoF()) < 1e-9);
    assertTrue(Math.abs(est.getWheelGripScale()[0] - 1.0) < 1e-9);
  }

  private static SwerveModuleVelocity[] uniform(double speed) {
    return new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO)
    };
  }

  @Test
  void gripEstimatorDoesNotInflateMuWhenPinnedAgainstWallOrCoastingOverBump() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    est.setEstimatedMu(0.85);
    // 1. Pinned against a wall pulling 120 A per motor with 0.03 g IMU acceleration (reproduces
    // real-robot log 221430 t=81.3s): must NEVER fall through to current-only mu inflation!
    SwerveModuleVelocity[] stalledStates = uniform(0.05);
    double[] pinnedCurrents = {120.0, 120.0, 120.0, 120.0};
    for (int i = 0; i < 60; i++) {
      est.update(stalledStates, pinnedCurrents, 0.0, 0.30, 0.02);
    }
    assertTrue(
        est.getEstimatedMu() <= 0.85 + 1e-6,
        "Wall-pinned 120 A stall must never inflate mu, got " + est.getEstimatedMu());

    // 2. Coasting at 2.5 m/s with near-zero motor current (3 A) over a 1.4 g bump/wall graze:
    // uncorroborated external impact must not inflate mu either.
    SwerveModuleVelocity[] coastStates = uniform(2.5);
    double[] coastCurrents = {3.0, 3.0, 3.0, 3.0};
    for (int i = 0; i < 10; i++) {
      est.update(coastStates, coastCurrents, 0.0, 13.7, 0.02);
    }
    assertTrue(
        est.getEstimatedMu() <= 0.85 + 1e-6,
        "Uncorroborated bump/wall impact at 3 A must not inflate mu, got " + est.getEstimatedMu());
  }

  @Test
  void gripEstimatorDoesNotDropGlobalMuDuringHighYawCornering() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    est.setEstimatedMu(1.0);
    // Translating at 1.8 m/s while spinning at 3.2 rad/s, with FL wheel spinning +1.0 m/s fast:
    // FL triggers per-wheel TCS trim while carrying lateral cornering force, so global mu holds.
    double omega = 3.2;
    SwerveModuleVelocity[] cornerStates = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      Translation2d loc = p.moduleLocation(i);
      double vx = (i == 0 ? 2.8 : 1.8) - omega * loc.getY();
      double vy = omega * loc.getX();
      cornerStates[i] =
          new SwerveModuleVelocity(Math.hypot(vx, vy), new Rotation2d(Math.atan2(vy, vx)));
    }
    double[] cornerCurrents = {40.0, 40.0, 40.0, 40.0};
    for (int i = 0; i < 15; i++) {
      est.update(cornerStates, cornerCurrents, omega, 6.0, 0.02);
    }
    assertTrue(
        est.getWheelGripScale()[0] < 0.90,
        "Expected per-wheel TCS trim on slipping corner, got " + est.getWheelGripScale()[0]);
    assertTrue(
        est.getEstimatedMu() >= 0.98,
        "High-yaw cornering must not drop global mu, got " + est.getEstimatedMu());
  }

  @Test
  void batteryBudgetIdentifiesResistanceUnderBackgroundLoadAndPreventsSag() {
    BatteryBudget budget = new BatteryBudget(10.2, 40.0, 160.0);
    double trueR = 0.015;
    double vNom = 12.6;
    double backgroundI = 50.0; // e.g., shooter idling

    // Alternate drivetrain pulses between 10 A and 90 A
    for (int i = 0; i < 60; i++) {
      double iDrv = (i % 2 == 0) ? 10.0 : 90.0;
      double v = vNom - (backgroundI + iDrv) * trueR;
      budget.update(v, iDrv);
    }
    assertTrue(
        Math.abs(budget.getEstimatedResistanceOhm() - trueR) < 0.004,
        "Estimated R was " + budget.getEstimatedResistanceOhm());

    // Heavy mechanism load sags battery to 9.8 V -> budget should tighten sharply
    double sagBudget = budget.update(9.8, 30.0);
    assertTrue(sagBudget < 120.0, "Expected tightened budget during sag: " + sagBudget);
  }
}
