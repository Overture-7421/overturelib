// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;

/**
 * Online battery impedance ({@code R_batt}, {@code V_oc}) estimator and brownout-free drivetrain
 * supply-current budgeter.
 *
 * <p>Uses differential voltage-vs-current steps ({@code -dV / dI_drive}) whenever drivetrain load
 * changes sharply, which naturally cancels steady background draws from shooters, intakes, and
 * electronics. From the live voltage and estimated resistance, computes the maximum additional
 * drivetrain supply current that keeps battery voltage above the configured floor.
 */
public final class BatteryBudget {
  private static final double kMinResistanceOhm = 0.010;
  private static final double kMaxResistanceOhm = 0.055;
  private static final double kMinDeltaCurrentA = 10.0;

  private final double voltageFloorV;
  private final double minBudgetA;
  private final double maxBudgetA;

  private double estimatedResistanceOhm = 0.020;
  private double estimatedVocV = 12.5;
  private double filteredBudgetA;
  private double prevVoltageV = Double.NaN;
  private double prevDriveCurrentA = Double.NaN;

  /**
   * Builds a battery budgeter with FRC-safe defaults (8.8 V sag floor -- 2.0 V above brownout --
   * and 70-160 A drivetrain supply current envelope).
   */
  public BatteryBudget() {
    this(8.8, 70.0, 160.0);
  }

  public BatteryBudget(double voltageFloorV, double minBudgetA, double maxBudgetA) {
    this.voltageFloorV = MathUtil.clamp(voltageFloorV, 7.5, 11.5);
    this.minBudgetA = Math.max(15.0, minBudgetA);
    this.maxBudgetA = Math.max(this.minBudgetA, maxBudgetA);
    this.filteredBudgetA = this.maxBudgetA;
  }

  /**
   * Updates the battery resistance/open-circuit-voltage estimate and returns the current safe total
   * drivetrain supply-current budget (amps).
   *
   * @param batteryVoltageV live measured battery voltage in volts
   * @param drivetrainSupplyCurrentA current total drivetrain supply current in amps
   * @return allowed total drivetrain supply current in amps for the next loop
   */
  public double update(double batteryVoltageV, double drivetrainSupplyCurrentA) {
    double v = MathUtil.clamp(batteryVoltageV, 6.0, 14.0);
    double iDrv = Math.max(0.0, drivetrainSupplyCurrentA);

    if (Double.isFinite(prevVoltageV)) {
      double dI = iDrv - prevDriveCurrentA;
      double dV = v - prevVoltageV;
      // Only update R on sharp drivetrain load changes where -dV/dI is physically positive.
      if (Math.abs(dI) >= kMinDeltaCurrentA && (dV * dI) < 0.0) {
        double rSample = MathUtil.clamp(-dV / dI, kMinResistanceOhm, kMaxResistanceOhm);
        estimatedResistanceOhm += 0.08 * (rSample - estimatedResistanceOhm);
      }
    }
    prevVoltageV = v;
    prevDriveCurrentA = iDrv;

    // Track open-circuit voltage estimate
    double vocSample = MathUtil.clamp(v + iDrv * estimatedResistanceOhm, 10.5, 13.2);
    estimatedVocV += 0.03 * (vocSample - estimatedVocV);

    // Remaining headroom above voltage floor: if other mechanisms are already sagging the battery,
    // headroom automatically shrinks so the drivetrain never pushes the robot into brownout.
    double headroomA = (v - voltageFloorV) / estimatedResistanceOhm;
    double rawBudgetA = MathUtil.clamp(iDrv + headroomA, minBudgetA, maxBudgetA);

    // Asymmetric smoothing: drop quickly on voltage sag, recover smoothly once voltage stabilizes.
    double alpha = rawBudgetA < filteredBudgetA ? 0.65 : 0.10;
    filteredBudgetA += alpha * (rawBudgetA - filteredBudgetA);
    return filteredBudgetA;
  }

  public double getEstimatedResistanceOhm() {
    return estimatedResistanceOhm;
  }

  public double getEstimatedVocV() {
    return estimatedVocV;
  }

  public double getCurrentBudgetA() {
    return filteredBudgetA;
  }
}
