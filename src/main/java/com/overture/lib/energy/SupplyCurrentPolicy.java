// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import edu.wpi.first.math.MathUtil;
import java.util.OptionalDouble;

/**
 * Pure in-process supply-current limiting policy shared by the swerve chassis, default mechanisms,
 * and {@link MechanismCurrentLimiter}.
 *
 * <p>Translates a whole-subsystem {@link EnergyBudget} current allowance into a per-motor supply
 * current limit by dividing evenly across all motors, clamping inside {@code [minPerMotorAmps,
 * maxPerMotorAmps]}, and suppressing redundant CAN configuration writes via a per-motor hysteresis
 * deadband.
 */
public final class SupplyCurrentPolicy {
  /** Default per-motor hysteresis deadband suppressing small redundant config writes, in amps. */
  public static final double kDefaultDeadbandPerMotorAmps = 2.5;

  private final int motorCount;
  private final double maxPerMotorAmps;
  private final double deadbandPerMotorAmps;
  private double minPerMotorAmps;
  private double lastAppliedPerMotorAmps;

  /**
   * Creates a supply-current policy with the default {@value #kDefaultDeadbandPerMotorAmps} A
   * per-motor hysteresis deadband.
   *
   * @param motorCount number of motors sharing the subsystem allowance (must be {@code >= 1})
   * @param minPerMotorAmps guaranteed minimum supply limit per motor during shedding, in amps
   * @param maxPerMotorAmps nominal unconstrained supply limit per motor, in amps
   * @param initialPerMotorAmps supply limit initially configured on hardware at boot, in amps
   */
  public SupplyCurrentPolicy(
      int motorCount, double minPerMotorAmps, double maxPerMotorAmps, double initialPerMotorAmps) {
    this(
        motorCount,
        minPerMotorAmps,
        maxPerMotorAmps,
        initialPerMotorAmps,
        kDefaultDeadbandPerMotorAmps);
  }

  /**
   * Creates a supply-current policy with an explicit per-motor hysteresis deadband.
   *
   * @param motorCount number of motors sharing the subsystem allowance (must be {@code >= 1})
   * @param minPerMotorAmps guaranteed minimum supply limit per motor during shedding, in amps
   * @param maxPerMotorAmps nominal unconstrained supply limit per motor, in amps
   * @param initialPerMotorAmps supply limit initially configured on hardware at boot, in amps
   * @param deadbandPerMotorAmps minimum per-motor change required before emitting a write, in amps
   */
  public SupplyCurrentPolicy(
      int motorCount,
      double minPerMotorAmps,
      double maxPerMotorAmps,
      double initialPerMotorAmps,
      double deadbandPerMotorAmps) {
    if (motorCount <= 0) {
      throw new IllegalArgumentException("SupplyCurrentPolicy requires motorCount >= 1");
    }
    this.motorCount = motorCount;
    double safeMin = Double.isFinite(minPerMotorAmps) ? Math.max(0.0, minPerMotorAmps) : 0.0;
    double safeMax =
        Double.isFinite(maxPerMotorAmps) ? Math.max(safeMin, maxPerMotorAmps) : safeMin;
    this.minPerMotorAmps = safeMin;
    this.maxPerMotorAmps = safeMax;
    this.deadbandPerMotorAmps =
        Double.isFinite(deadbandPerMotorAmps) ? Math.max(0.0, deadbandPerMotorAmps) : 0.0;
    this.lastAppliedPerMotorAmps =
        Double.isFinite(initialPerMotorAmps) ? initialPerMotorAmps : safeMax;
  }

  /**
   * Evaluates a new total-subsystem supply-current allowance and returns the updated per-motor
   * limit only when it differs from the last applied limit by at least the deadband.
   *
   * @param totalSubsystemAmps total supply current granted to the whole subsystem, in amps
   * @return new per-motor supply current limit to apply, or empty if suppressed by deadband/NaN
   */
  public OptionalDouble evaluateTotalAllowanceAmps(double totalSubsystemAmps) {
    if (!Double.isFinite(totalSubsystemAmps)) {
      return OptionalDouble.empty();
    }
    double perMotor =
        MathUtil.clamp(totalSubsystemAmps / motorCount, minPerMotorAmps, maxPerMotorAmps);
    double delta = Math.abs(perMotor - lastAppliedPerMotorAmps);
    boolean atEndpoint =
        (perMotor <= minPerMotorAmps + 1e-9 || perMotor >= maxPerMotorAmps - 1e-9) && delta > 1e-6;
    if (!atEndpoint && delta < deadbandPerMotorAmps - 1e-9) {
      return OptionalDouble.empty();
    }
    lastAppliedPerMotorAmps = perMotor;
    return OptionalDouble.of(perMotor);
  }

  /**
   * Updates the guaranteed per-motor minimum supply floor (clamped to {@code [0,
   * maxPerMotorAmps]}).
   *
   * @param minPerMotorAmps new per-motor floor in amps
   */
  public void setMinPerMotorAmps(double minPerMotorAmps) {
    double safe = Double.isFinite(minPerMotorAmps) ? Math.max(0.0, minPerMotorAmps) : 0.0;
    this.minPerMotorAmps = MathUtil.clamp(safe, 0.0, maxPerMotorAmps);
  }

  /**
   * Returns how many motors share this subsystem's allowance.
   *
   * @return motor count
   */
  public int getMotorCount() {
    return motorCount;
  }

  /**
   * Returns the guaranteed minimum per-motor supply limit floor, in amps.
   *
   * @return minimum per-motor supply limit in amps
   */
  public double getMinPerMotorAmps() {
    return minPerMotorAmps;
  }

  /**
   * Returns the nominal maximum per-motor supply limit, in amps.
   *
   * @return maximum per-motor supply limit in amps
   */
  public double getMaxPerMotorAmps() {
    return maxPerMotorAmps;
  }

  /**
   * Returns the total-subsystem floor ({@code motorCount * minPerMotorAmps}) for {@link
   * EnergyBudget#registerConsumer}.
   *
   * @return minimum total subsystem allowance in amps
   */
  public double getMinTotalAmps() {
    return motorCount * minPerMotorAmps;
  }

  /**
   * Returns the total-subsystem nominal ceiling ({@code motorCount * maxPerMotorAmps}) for {@link
   * EnergyBudget#registerConsumer}.
   *
   * @return maximum total subsystem allowance in amps
   */
  public double getMaxTotalAmps() {
    return motorCount * maxPerMotorAmps;
  }

  /**
   * Returns the most recently emitted (or initial) per-motor supply limit, in amps.
   *
   * @return last applied per-motor supply limit in amps
   */
  public double getLastAppliedPerMotorAmps() {
    return lastAppliedPerMotorAmps;
  }
}
