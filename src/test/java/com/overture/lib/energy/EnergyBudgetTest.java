// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class EnergyBudgetTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @BeforeEach
  void setUp() {
    Logging.registerSink(new MockLogSink());
  }

  @AfterEach
  void tearDown() {
    Logging.resetSink();
  }

  @Test
  void breakerTripTimesAndCoolingMatch120ACurve() {
    assertTrue(Double.isInfinite(BreakerThermalMath.tripTimeSeconds(120.0, 120.0)));
    assertEquals(22.0, BreakerThermalMath.tripTimeSeconds(240.0, 120.0), 1.0);
    assertEquals(5.5, BreakerThermalMath.tripTimeSeconds(360.0, 120.0), 0.3);

    BreakerModel model = new BreakerModel(120.0);
    for (int i = 0; i < 400; i++) {
      model.update(120.0, 0.05);
    }
    assertEquals(0.0, model.getHeat(), 1e-9);

    double elapsed = 0.0;
    while (model.getHeat() < 1.0 && elapsed < 30.0) {
      model.update(240.0, 0.05);
      elapsed += 0.05;
    }
    assertEquals(22.0, elapsed, 1.1);
    assertTrue(model.isCritical());

    double hot = model.getHeat();
    for (int i = 0; i < 200; i++) {
      model.update(0.0, 0.05);
    }
    assertTrue(model.getHeat() < hot * 0.85);
  }

  @Test
  void priorityAllocationProtectsCriticalSubsystemsBeforeDrivetrain() {
    // Priority order: Shooter (min 20, max 50), Intake (min 10, max 30), Drive (min 40, max 160).
    double[] mins = {20.0, 10.0, 40.0};
    double[] maxs = {50.0, 30.0, 160.0};

    // Tight budget (120 A): Shooter gets full 50 A, Intake gets full 30 A, Drive absorbs trim (40
    // A).
    double[] tight = CurrentBudgetMath.allocateByPriority(120.0, mins, maxs);
    assertEquals(50.0, tight[0], 1e-9);
    assertEquals(30.0, tight[1], 1e-9);
    assertEquals(40.0, tight[2], 1e-9);

    // Severe budget (100 A): Shooter keeps full 50 A, Intake trims to 10 A, Drive stays at floor 40
    // A.
    double[] severe = CurrentBudgetMath.allocateByPriority(100.0, mins, maxs);
    assertEquals(50.0, severe[0], 1e-9);
    assertEquals(10.0, severe[1], 1e-9);
    assertEquals(40.0, severe[2], 1e-9);

    assertEquals(45.0, CurrentBudgetMath.quantizeLimitAmps(48.9, 5.0, 20.0, 60.0), 1e-9);
    assertEquals(20.0, CurrentBudgetMath.quantizeLimitAmps(12.0, 5.0, 20.0, 60.0), 1e-9);
  }

  @Test
  void energyBudgetDoesNotThrottleInNormalPlayAndThrottlesQuantizedWhenHot() {
    double[] pdhCurrent = {90.0};
    List<Double> shooterCalls = new ArrayList<>();
    List<Double> driveCalls = new ArrayList<>();
    try (EnergyBudget budget = new EnergyBudget(120.0, () -> pdhCurrent[0])) {
      budget.registerConsumer(
          "Shooter", EnergyBudget.kPriorityCritical, 20.0, 50.0, shooterCalls::add);
      budget.registerConsumer(
          "Drivetrain", EnergyBudget.kPriorityDrivetrain, 40.0, 160.0, driveCalls::add);

      // Normal play (90 A): zero breaker heat, zero hardware limit writes.
      for (int i = 0; i < 100; i++) {
        double allowed = budget.update(115.0, 80.0, 55.0, 115.0, 0.02, i * 0.02);
        assertEquals(115.0, allowed, 1e-9);
      }
      assertFalse(budget.getBreakerModel().isWarning());
      assertTrue(shooterCalls.isEmpty());
      assertTrue(driveCalls.isEmpty());

      // Sustained heavy draw (300 A): heats breaker past warning -> throttles drivetrain first
      // while
      // leaving shooter untouched at 50 A.
      pdhCurrent[0] = 300.0;
      double t = 2.0;
      double lastAllowed = 115.0;
      for (int i = 0; i < 450; i++) {
        t += 0.02;
        lastAllowed = budget.update(115.0, 220.0, 55.0, 115.0, 0.02, t);
      }
      assertTrue(budget.getBreakerModel().isWarning());
      assertTrue(lastAllowed < 105.0);
      assertFalse(driveCalls.isEmpty());
      assertTrue(driveCalls.get(driveCalls.size() - 1) < 160.0);
      assertTrue(shooterCalls.isEmpty());
    }
  }

  @Test
  void energyBudgetAccountsForPdhMechanismDrawAndShedsHardwareLoadUnderSevereVoltageSag() {
    double[] pdhCurrent = {210.0}; // 60 A drive + 150 A unreported mechanism draw via PDH
    List<Double> shooterCalls = new ArrayList<>();
    List<Double> indexerCalls = new ArrayList<>();
    List<Double> driveCalls = new ArrayList<>();
    List<Double> rollerCalls = new ArrayList<>();
    try (EnergyBudget budget = new EnergyBudget(120.0, () -> pdhCurrent[0])) {
      budget.registerConsumer(
          "Shooter", EnergyBudget.kPriorityCritical, 60.0, 140.0, shooterCalls::add);
      budget.registerConsumer(
          "Indexer", EnergyBudget.kPriorityAuxiliary, 40.0, 160.0, indexerCalls::add);
      budget.registerConsumer(
          "Drivetrain", EnergyBudget.kPriorityDrivetrain, 55.0, 240.0, driveCalls::add);
      budget.registerConsumer(
          "Rollers", EnergyBudget.kPriorityDrivetrain + 5, 20.0, 80.0, rollerCalls::add);

      // Prime unsagged state at t = 0: zero writes.
      budget.update(115.0, 60.0, 55.0, 115.0, 0.02, 0.02);
      assertTrue(shooterCalls.isEmpty());
      assertTrue(driveCalls.isEmpty());

      // Severe voltage sag (sagDrivetrainBudget floored at 55 A) on a cold breaker: must shed
      // non-critical consumers (Rollers, Drivetrain, Indexer) down to their floors while leaving
      // kPriorityCritical Shooter untouched so critical scoring flywheels never pulse/starve on
      // transient voltage dips.
      budget.update(55.0, 60.0, 55.0, 115.0, 0.02, 0.04);
      assertEquals(20.0, rollerCalls.get(rollerCalls.size() - 1), 1e-6);
      assertEquals(55.0, driveCalls.get(driveCalls.size() - 1), 1e-6);
      assertEquals(40.0, indexerCalls.get(indexerCalls.size() - 1), 1e-6);
      assertTrue(
          shooterCalls.isEmpty(),
          "Critical shooter limit must stay untouched under cold-breaker transient voltage sag");

      // Thermal shedding with PDH mechanism draw (150 A non-drive) must deduct mechanism current
      // from thermalDrivetrainAllowance instead of assuming only 4 A electronics draw, and
      // critical breaker heat still sheds all tiers including Shooter when needed.
      pdhCurrent[0] = 320.0; // 170 A drive + 150 A mechanisms
      double t = 0.06;
      double allowed = 115.0;
      for (int i = 0; i < 400; i++) {
        t += 0.02;
        allowed = budget.update(115.0, 170.0, 55.0, 115.0, 0.02, t);
      }
      assertTrue(budget.getBreakerModel().isWarning());
      assertEquals(55.0, allowed, 1e-6);
    }
  }

  @Test
  void powerDistributionCurrentSourceBacksOffWhenCanMissingAndRecovers() {
    int[] calls = {0};
    double[] reading = {Double.NaN};
    PowerDistributionCurrentSource source =
        new PowerDistributionCurrentSource(() -> {
          calls[0]++;
          return reading[0];
        });

    // Consecutive invalid readings trip backoff after kMaxConsecutiveFailures (5) calls.
    for (int i = 0; i < 100; i++) {
      assertTrue(Double.isNaN(source.getAsDouble()));
    }
    assertEquals(5, calls[0], "Must stop polling missing PDH/PDP CAN after 5 consecutive failures");

    // After the retry interval (250 skipped calls), a single probe detects recovery.
    reading[0] = 42.5;
    double recovered = Double.NaN;
    for (int i = 0; i < 200; i++) {
      recovered = source.getAsDouble();
      if (Double.isFinite(recovered)) {
        break;
      }
    }
    assertEquals(42.5, recovered, 1e-9);
    assertEquals(6, calls[0]);
  }
}
