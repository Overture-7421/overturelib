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
    double[] loads = {167.0, 167.0, 167.0, 167.0};

    // Simulate FL wheel spinning fast on slick carpet (low force 40 A -> ~102 N / 167 N = 0.61 mu)
    SwerveModuleVelocity[] slipStates = {
      new SwerveModuleVelocity(3.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO)
    };
    double[] slipCurrents = {40.0, 40.0, 40.0, 40.0};
    for (int i = 0; i < 30; i++) {
      est.update(slipStates, slipCurrents, loads, 0.0, 6.0, 0.02);
    }
    assertTrue(est.getEstimatedMu() < 0.85, "Expected mu to drop on slip: " + est.getEstimatedMu());
    assertTrue(est.getWheelGripScale()[0] < 0.85, "Expected TCS trim on slipping FL wheel");

    // Simulate clean high-grip acceleration (1.1 g) -> mu should recover upward
    SwerveModuleVelocity[] cleanStates = {
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO)
    };
    double[] highCurrents = {70.0, 70.0, 70.0, 70.0};
    for (int i = 0; i < 80; i++) {
      est.update(cleanStates, highCurrents, loads, 0.0, 10.5, 0.02);
    }
    assertTrue(est.getEstimatedMu() > 0.95, "Expected mu to recover: " + est.getEstimatedMu());
    assertTrue(est.getWheelGripScale()[0] > 0.98, "Expected TCS trim to recover");
  }

  @Test
  void gripEstimatorAdaptsDownQuicklyAndComputesSmoothedPersistedMu() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    double[] loads = {167.0, 167.0, 167.0, 167.0};

    // Too little driving (< 20 m) must not overwrite persisted mu.
    SwerveModuleVelocity[] slipStates = {
      new SwerveModuleVelocity(3.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.0, Rotation2d.ZERO)
    };
    double[] slipCurrents = {40.0, 40.0, 40.0, 40.0};
    for (int i = 0; i < 15; i++) {
      est.update(slipStates, slipCurrents, loads, 0.0, 6.0, 0.02);
    }
    assertTrue(
        est.getEstimatedMu() < 0.85,
        "Expected fast downward adaptation within 0.3s of confirmed slip, got "
            + est.getEstimatedMu());
    assertTrue(Double.isNaN(est.finishSessionAndComputePersistedMu(1.10)));

    // Drive > 20 m on slick carpet -> persisted mu blends 50/50 with previous saved value.
    for (int i = 0; i < 600; i++) {
      est.update(slipStates, slipCurrents, loads, 0.0, 6.0, 0.02);
    }
    double saved = est.finishSessionAndComputePersistedMu(1.10);
    assertTrue(Double.isFinite(saved) && saved < 0.92 && saved >= 0.65, "Saved mu=" + saved);

    // Boot-time seed & reset behavior.
    GripEstimator rebooted = new GripEstimator(p);
    rebooted.setEstimatedMu(saved);
    assertTrue(Math.abs(rebooted.getEstimatedMu() - saved) < 1e-9);
    rebooted.resetEstimatedMu();
    assertTrue(Math.abs(rebooted.getEstimatedMu() - p.defaultCoF()) < 1e-9);
  }

  @Test
  void gripEstimatorDoesNotInflateMuWhenPinnedAgainstWallOrCoastingOverBump() {
    ChassisProfile p = profile();
    GripEstimator est = new GripEstimator(p);
    est.setEstimatedMu(0.85);
    double[] loads = {167.0, 167.0, 167.0, 167.0};

    // 1. Pinned against a wall pulling 120 A per motor with 0.03 g IMU acceleration (reproduces
    // real-robot log 221430 t=81.3s): must NEVER fall through to current-only mu inflation!
    SwerveModuleVelocity[] stalledStates = {
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO)
    };
    double[] pinnedCurrents = {120.0, 120.0, 120.0, 120.0};
    for (int i = 0; i < 60; i++) {
      est.update(stalledStates, pinnedCurrents, loads, 0.0, 0.30, 0.02);
    }
    assertTrue(
        est.getEstimatedMu() <= 0.85 + 1e-6,
        "Wall-pinned 120 A stall must never inflate mu, got " + est.getEstimatedMu());

    // 2. Coasting at 2.5 m/s with near-zero motor current (3 A) over a 1.4 g bump/wall graze:
    // uncorroborated external impact must not inflate mu either.
    SwerveModuleVelocity[] coastStates = {
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO),
      new SwerveModuleVelocity(2.5, Rotation2d.ZERO)
    };
    double[] coastCurrents = {3.0, 3.0, 3.0, 3.0};
    for (int i = 0; i < 10; i++) {
      est.update(coastStates, coastCurrents, loads, 0.0, 13.7, 0.02);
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
    double[] loads = {167.0, 167.0, 167.0, 167.0};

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
      est.update(cornerStates, cornerCurrents, loads, omega, 6.0, 0.02);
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
