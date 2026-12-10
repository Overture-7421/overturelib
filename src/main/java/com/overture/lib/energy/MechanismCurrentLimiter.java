// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.overture.lib.utils.HardwareConfigQueue;
import com.overture.lib.utils.PhoenixUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotState;
import java.util.Objects;
import java.util.concurrent.Executor;
import java.util.function.Consumer;

/**
 * Slim Phoenix 6 hardware adapter for custom single- or multi-motor {@link TalonFX} mechanisms
 * outside {@code BaseMechanism} that are throttled by {@link EnergyBudget}.
 *
 * <p>Delegates per-motor splitting, floor clamping, and hysteresis deadband to {@link
 * SupplyCurrentPolicy}, preserves stator and lower-limit timing, and serializes every Phoenix 6
 * config write off the main loop through {@link HardwareConfigQueue}.
 */
public final class MechanismCurrentLimiter {
  private static final double kConfigApplyTimeoutSec = 0.05;

  private final TalonFX[] motors;
  private final SupplyCurrentPolicy policy;
  private final CurrentLimitsConfigs baseLimits;
  private final Consumer<CurrentLimitsConfigs> applier;
  private final Executor configQueue;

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
    this.motors = motors;
    this.baseLimits = copyLimits(baseLimits);
    this.policy =
        new SupplyCurrentPolicy(
            motorCount, minPerMotorAmps, maxPerMotorAmps, this.baseLimits.SupplyCurrentLimit);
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
    policy
        .evaluateTotalAllowanceAmps(totalSubsystemAmps)
        .ifPresent(
            perMotor -> {
              CurrentLimitsConfigs next = buildUpdatedLimits(baseLimits, perMotor);
              configQueue.execute(() -> applier.accept(next));
            });
  }

  /**
   * Returns the most recently applied per-motor supply current limit, in amps.
   *
   * @return last applied per-motor supply current limit, in amps
   */
  public double getLastAppliedPerMotorAmps() {
    return policy.getLastAppliedPerMotorAmps();
  }

  /**
   * Builds a fresh {@link CurrentLimitsConfigs} updating only supply limit and clamping lower limit
   * while preserving stator limits and lower-limit timing.
   *
   * @param base baseline limits
   * @param perMotorAmps new per-motor supply limit in amps
   * @return updated Phoenix {@link CurrentLimitsConfigs}
   */
  public static CurrentLimitsConfigs buildUpdatedLimits(
      CurrentLimitsConfigs base, double perMotorAmps) {
    Objects.requireNonNull(base, "base");
    return new CurrentLimitsConfigs()
        .withStatorCurrentLimitEnable(base.StatorCurrentLimitEnable)
        .withStatorCurrentLimit(base.StatorCurrentLimit)
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(perMotorAmps)
        .withSupplyCurrentLowerLimit(Math.min(perMotorAmps, base.SupplyCurrentLowerLimit))
        .withSupplyCurrentLowerTime(base.SupplyCurrentLowerTime);
  }

  /** Applies {@code config} to every bound {@link TalonFX} on the serialized config worker. */
  private void applyToHardware(CurrentLimitsConfigs config) {
    for (TalonFX motor : motors) {
      if (RobotBase.isSimulation() && !RobotState.isEnabled()) {
        return;
      }
      if (motor != null) {
        PhoenixUtil.applyRuntimeConfig(
            () -> motor.getConfigurator().apply(config, kConfigApplyTimeoutSec),
            "Mechanism motor " + motor.getDeviceID());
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
