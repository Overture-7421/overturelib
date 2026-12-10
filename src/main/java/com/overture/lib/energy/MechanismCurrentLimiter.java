// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.overture.lib.utils.HardwareConfigQueue;
import java.util.Objects;
import java.util.concurrent.Executor;
import java.util.function.Consumer;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;

/**
 * Shared asynchronous supply-current limiter for single- or multi-motor {@link TalonFX} mechanisms
 * throttled by {@link EnergyBudget}.
 *
 * <p>Splits a total subsystem allowance evenly across all motors in the mechanism, preserves stator
 * limits and lower-limit timing, suppresses redundant CAN writes via a hysteresis deadband, and
 * serializes every Phoenix 6 config write off the main loop through {@link
 * HardwareConfigQueue#enqueue(Runnable)}.
 */
public final class MechanismCurrentLimiter {
  private static final double kDefaultDeadbandAmps = 2.5;
  private static final double kConfigApplyTimeoutSec = 0.05;

  private final TalonFX[] motors;
  private final int motorCount;
  private final CurrentLimitsConfigs baseLimits;
  private final double minPerMotorAmps;
  private final double maxPerMotorAmps;
  private final Consumer<CurrentLimitsConfigs> applier;
  private final Executor configQueue;
  private double lastAppliedPerMotorAmps;

  /**
   * Creates an asynchronous supply-current limiter for {@code motors} derived from {@code
   * baseLimits}. Works with both {@link TalonFX} and {@link
   * com.overture.lib.motorcontrollers.OverTalonFX}.
   *
   * @param baseLimits baseline {@link CurrentLimitsConfigs} from the subsystem's motor config
   * @param minPerMotorAmps minimum allowed supply current limit per motor, in amps
   * @param maxPerMotorAmps maximum allowed supply current limit per motor, in amps
   * @param motors one or more motors belonging to this mechanism
   */
  public MechanismCurrentLimiter(
      CurrentLimitsConfigs baseLimits,
      double minPerMotorAmps,
      double maxPerMotorAmps,
      TalonFX... motors) {
    this(
        baseLimits,
        minPerMotorAmps,
        maxPerMotorAmps,
        Objects.requireNonNull(motors, "motors").length,
        motors.clone(),
        null,
        HardwareConfigQueue::enqueueWhenSimEnabled);
  }

  /** Package-private constructor injecting a deterministic config sink and queue for unit tests. */
  MechanismCurrentLimiter(
      CurrentLimitsConfigs baseLimits,
      double minPerMotorAmps,
      double maxPerMotorAmps,
      int motorCount,
      Consumer<CurrentLimitsConfigs> testApplier,
      Executor testQueue) {
    this(
        baseLimits,
        minPerMotorAmps,
        maxPerMotorAmps,
        motorCount,
        new TalonFX[0],
        Objects.requireNonNull(testApplier, "testApplier"),
        Objects.requireNonNull(testQueue, "testQueue"));
  }

  /** Internal shared constructor validating bounds and copying {@code baseLimits}. */
  private MechanismCurrentLimiter(
      CurrentLimitsConfigs baseLimits,
      double minPerMotorAmps,
      double maxPerMotorAmps,
      int motorCount,
      TalonFX[] motors,
      Consumer<CurrentLimitsConfigs> testApplier,
      Executor configQueue) {
    Objects.requireNonNull(baseLimits, "baseLimits");
    if (motorCount <= 0) {
      throw new IllegalArgumentException("MechanismCurrentLimiter requires at least one motor");
    }
    this.motors = motors;
    this.motorCount = motorCount;
    this.baseLimits = copyLimits(baseLimits);
    this.minPerMotorAmps = Math.max(0.0, minPerMotorAmps);
    this.maxPerMotorAmps = Math.max(this.minPerMotorAmps, maxPerMotorAmps);
    this.lastAppliedPerMotorAmps = this.baseLimits.SupplyCurrentLimit;
    this.applier = testApplier != null ? testApplier : this::applyToHardware;
    this.configQueue = configQueue;
  }

  /**
   * Asynchronously applies a new total subsystem supply-current allowance split evenly across all
   * motors in this mechanism. Pass {@code limiter::applyTotalLimitAmps} directly to {@link
   * EnergyBudget#registerConsumer}.
   *
   * @param totalSubsystemAmps total supply current budget allocated to this mechanism, in amps
   */
  public void applyTotalLimitAmps(double totalSubsystemAmps) {
    if (!Double.isFinite(totalSubsystemAmps)) {
      return;
    }
    double perMotor = Math.clamp(totalSubsystemAmps / motorCount, minPerMotorAmps, maxPerMotorAmps);
    if (Math.abs(perMotor - lastAppliedPerMotorAmps) < kDefaultDeadbandAmps) {
      return;
    }
    lastAppliedPerMotorAmps = perMotor;
    CurrentLimitsConfigs next =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(baseLimits.StatorCurrentLimitEnable)
            .withStatorCurrentLimit(baseLimits.StatorCurrentLimit)
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(perMotor)
            .withSupplyCurrentLowerLimit(Math.min(perMotor, baseLimits.SupplyCurrentLowerLimit))
            .withSupplyCurrentLowerTime(baseLimits.SupplyCurrentLowerTime);
    configQueue.execute(() -> applier.accept(next));
  }

  /**
   * Returns the most recently applied per-motor supply current limit, in amps.
   *
   * @return last applied per-motor supply current limit, in amps
   */
  public double getLastAppliedPerMotorAmps() {
    return lastAppliedPerMotorAmps;
  }

  /**
   * Returns the summed live supply current draw across all bound {@link TalonFX} motors, in amps.
   * Pass this to {@link EnergyBudget#reportCurrentUsage(String, double)} when running without a
   * whole-robot PDH current source.
   *
   * @return summed non-negative supply current across all bound motors, in amps
   */
  public double getTotalSupplyCurrentAmps() {
    double sum = 0.0;
    for (TalonFX motor : motors) {
      if (motor != null) {
        double draw = motor.getSupplyCurrent().getValueAsDouble();
        if (Double.isFinite(draw) && draw > 0.0) {
          sum += draw;
        }
      }
    }
    return sum;
  }

  /** Applies {@code config} to every bound {@link TalonFX} on the serialized config worker. */
  /** Applies {@code config} to every bound {@link TalonFX} on the serialized config worker. */
  private void applyToHardware(CurrentLimitsConfigs config) {
    for (TalonFX motor : motors) {
      if (RobotBase.isSimulation() && !RobotState.isEnabled()) {
        return;
      }
      if (motor != null) {
        motor.getConfigurator().apply(config, kConfigApplyTimeoutSec);
      }
    }
  }

  /** Defensively clones baseline limits so later mutations by the caller do not leak in. */
  private static CurrentLimitsConfigs copyLimits(CurrentLimitsConfigs src) {
    return new CurrentLimitsConfigs()
        .withStatorCurrentLimitEnable(src.StatorCurrentLimitEnable)
        .withStatorCurrentLimit(src.StatorCurrentLimit)
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(src.SupplyCurrentLimit)
        .withSupplyCurrentLowerLimit(src.SupplyCurrentLowerLimit)
        .withSupplyCurrentLowerTime(src.SupplyCurrentLowerTime);
  }
}
