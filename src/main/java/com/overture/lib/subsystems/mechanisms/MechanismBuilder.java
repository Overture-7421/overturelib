// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.subsystems.swerve.CoastRequest;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Shared fluent builder base class inherited by every OvertureLib mechanism {@code Config.Builder}.
 *
 * <p>Provides one consistent student-facing API for followers, inversions, neutral mode, FOC, Slot0
 * PID/feedforward, Motion Magic constraints, stator/supply current limits, {@link EnergyBudget}
 * registration, disabled coasting, thermal alerts, CAN update rates, and raw Phoenix customization
 * hooks.
 *
 * @param <B> concrete fluent builder subtype
 */
public abstract class MechanismBuilder<B extends MechanismBuilder<B>> {
  final String name;
  final int leaderCanId;
  final CANBus canBus;
  final List<FollowerConfig> followers = new ArrayList<>();

  boolean inverted = false;
  NeutralModeValue neutralMode;
  boolean enableFOC = true;
  double statorCurrentLimitAmps = MechanismMotorConfig.kDefaultStatorCurrentLimitAmps;
  double supplyCurrentLimitAmps = MechanismMotorConfig.kDefaultSupplyCurrentLimitAmps;
  double supplyCurrentLowerLimitAmps = 0.0;
  double supplyCurrentLowerTimeSec = 0.0;
  double minSupplyCurrentPerMotorAmps = MechanismMotorConfig.kDefaultMinSupplyCurrentPerMotorAmps;
  double kP = 0.0;
  double kI = 0.0;
  double kD = 0.0;
  double kS = 0.0;
  double kV = 0.0;
  double kG = 0.0;
  double kA = 0.0;
  double motionMagicCruiseVelocity = 0.0;
  double motionMagicAcceleration = 0.0;
  double motionMagicJerk = 0.0;
  EnergyBudget energyBudget = null;
  int energyPriority = EnergyBudget.kPriorityAuxiliary;
  CoastRequest coastRequest;
  double tempWarningCelsius = MechanismMotorConfig.kDefaultTempWarningCelsius;
  double positionUpdateHz = MechanismMotorConfig.kDefaultPositionUpdateHz;
  double velocityUpdateHz = MechanismMotorConfig.kDefaultVelocityUpdateHz;
  Consumer<TalonFXConfiguration> talonCustomizer = null;

  /**
   * Initializes shared mechanism builder state with mechanism-appropriate neutral-mode and coast
   * defaults.
   *
   * @param name unique mechanism name (used for telemetry path, alerts, and EnergyBudget)
   * @param leaderCanId CAN ID of the leader TalonFX
   * @param canBus CAN bus hosting the mechanism's devices
   * @param defaultNeutralMode default motor neutral mode ({@code Brake} for position axes, {@code
   *     Coast} for flywheels/rollers)
   * @param defaultCoastRequest default disabled coast policy
   */
  protected MechanismBuilder(
      String name,
      int leaderCanId,
      CANBus canBus,
      NeutralModeValue defaultNeutralMode,
      CoastRequest defaultCoastRequest) {
    if (Objects.requireNonNull(name, "name").isBlank()) {
      throw new IllegalArgumentException("Mechanism name must not be blank");
    }
    if (leaderCanId < 0) {
      throw new IllegalArgumentException("leaderCanId must be non-negative: " + leaderCanId);
    }
    this.name = name;
    this.leaderCanId = leaderCanId;
    this.canBus = Objects.requireNonNull(canBus, "canBus");
    this.neutralMode = Objects.requireNonNull(defaultNeutralMode, "defaultNeutralMode");
    this.coastRequest = Objects.requireNonNull(defaultCoastRequest, "defaultCoastRequest");
  }

  /**
   * Returns {@code this} typed as the concrete builder subtype for fluent chaining.
   *
   * @return concrete builder instance
   */
  protected abstract B self();

  /**
   * Adds a mechanically linked follower TalonFX on the same CAN bus.
   *
   * @param canId follower CAN ID
   * @param opposed {@code true} if spinning opposite to the leader, {@code false} if aligned
   * @return this builder
   */
  public B addFollower(int canId, boolean opposed) {
    followers.add(new FollowerConfig(canId, opposed));
    return self();
  }

  /**
   * Adds a mechanically linked follower motor described by {@link FollowerConfig}.
   *
   * @param follower follower wiring descriptor
   * @return this builder
   */
  public B addFollower(FollowerConfig follower) {
    followers.add(Objects.requireNonNull(follower, "follower"));
    return self();
  }

  /**
   * Sets whether the leader motor positive direction is clockwise ({@code true}) or
   * counter-clockwise ({@code false}, default).
   *
   * @param inverted {@code true} for clockwise-positive inversion
   * @return this builder
   */
  public B inverted(boolean inverted) {
    this.inverted = inverted;
    return self();
  }

  /**
   * Sets the baseline neutral mode ({@code Brake} or {@code Coast}).
   *
   * @param neutralMode desired neutral mode
   * @return this builder
   */
  public B neutralMode(NeutralModeValue neutralMode) {
    this.neutralMode = Objects.requireNonNull(neutralMode, "neutralMode");
    return self();
  }

  /**
   * Enables or disables Phoenix Pro FOC on control requests (enabled by default).
   *
   * @param enableFOC {@code true} to enable FOC
   * @return this builder
   */
  public B enableFOC(boolean enableFOC) {
    this.enableFOC = enableFOC;
    return self();
  }

  /**
   * Configures Slot0 proportional, integral, and derivative feedback gains.
   *
   * @param kP proportional gain
   * @param kI integral gain
   * @param kD derivative gain
   * @return this builder
   */
  public B pid(double kP, double kI, double kD) {
    this.kP = kP;
    this.kI = kI;
    this.kD = kD;
    return self();
  }

  /**
   * Configures Slot0 static and velocity feedforward gains (for gravity-free axes such as turrets,
   * flywheels, rollers, or hoods).
   *
   * @param kS static friction feedforward volts
   * @param kV velocity feedforward volts per mechanism unit/sec
   * @return this builder
   */
  public B feedforward(double kS, double kV) {
    this.kS = kS;
    this.kV = kV;
    return self();
  }

  /**
   * Configures Slot0 static, velocity, and gravity feedforward gains (for elevators and arms).
   *
   * @param kS static friction feedforward volts
   * @param kV velocity feedforward volts per mechanism unit/sec
   * @param kG gravity feedforward volts
   * @return this builder
   */
  public B feedforward(double kS, double kV, double kG) {
    this.kS = kS;
    this.kV = kV;
    this.kG = kG;
    return self();
  }

  /**
   * Sets Slot0 acceleration feedforward gain {@code kA}.
   *
   * @param kA acceleration feedforward volts per mechanism unit/sec^2
   * @return this builder
   */
  public B kA(double kA) {
    this.kA = kA;
    return self();
  }

  /**
   * Configures Motion Magic cruise velocity and acceleration in mechanism units (meters/s for
   * elevators, mechanism rotations/s for angular axes).
   *
   * @param cruiseVelocity cruise velocity in mechanism units per second
   * @param acceleration acceleration in mechanism units per second squared
   * @return this builder
   */
  public B motionMagic(double cruiseVelocity, double acceleration) {
    return motionMagic(cruiseVelocity, acceleration, 0.0);
  }

  /**
   * Configures Motion Magic cruise velocity, acceleration, and jerk in mechanism units.
   *
   * @param cruiseVelocity cruise velocity in mechanism units per second
   * @param acceleration acceleration in mechanism units per second squared
   * @param jerk jerk in mechanism units per second cubed ({@code 0.0} for trapezoidal profile)
   * @return this builder
   */
  public B motionMagic(double cruiseVelocity, double acceleration, double jerk) {
    this.motionMagicCruiseVelocity = Math.max(0.0, cruiseVelocity);
    this.motionMagicAcceleration = Math.max(0.0, acceleration);
    this.motionMagicJerk = Math.max(0.0, jerk);
    return self();
  }

  /**
   * Sets per-motor stator and supply current limits, in amps.
   *
   * @param statorAmps per-motor stator current limit in amps
   * @param supplyAmps per-motor nominal supply current limit in amps
   * @return this builder
   */
  public B currentLimitsAmps(double statorAmps, double supplyAmps) {
    this.statorCurrentLimitAmps = Math.max(0.0, statorAmps);
    this.supplyCurrentLimitAmps = Math.max(0.0, supplyAmps);
    return self();
  }

  /**
   * Configures the Phoenix 6 secondary supply current lower threshold and trigger time.
   *
   * @param lowerAmps lower supply current threshold in amps
   * @param lowerTimeSec continuous time above lower limit before throttling, in seconds
   * @return this builder
   */
  public B supplyCurrentLowerLimit(double lowerAmps, double lowerTimeSec) {
    this.supplyCurrentLowerLimitAmps = Math.max(0.0, lowerAmps);
    this.supplyCurrentLowerTimeSec = Math.max(0.0, lowerTimeSec);
    return self();
  }

  /**
   * Sets the minimum per-motor supply current floor applied when {@link EnergyBudget} throttles
   * this mechanism, in amps.
   *
   * @param minPerMotorAmps per-motor supply floor in amps
   * @return this builder
   */
  public B minSupplyCurrentPerMotorAmps(double minPerMotorAmps) {
    this.minSupplyCurrentPerMotorAmps = Math.max(0.0, minPerMotorAmps);
    return self();
  }

  /**
   * Automatically registers this mechanism with {@code budget} at {@code priority} during
   * construction using the configured {@code minSupplyCurrentPerMotorAmps} floor and nominal supply
   * limit ceiling.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (lower value = higher priority, e.g. {@link
   *     EnergyBudget#kPriorityCritical})
   * @return this builder
   */
  public B energyBudget(EnergyBudget budget, int priority) {
    this.energyBudget = Objects.requireNonNull(budget, "budget");
    this.energyPriority = priority;
    return self();
  }

  /**
   * Automatically registers this mechanism with {@code budget} at {@code priority} with an explicit
   * per-motor minimum supply floor during thermal/sag shedding.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (lower value = higher priority)
   * @param minPerMotorAmps minimum per-motor supply allowance floor, in amps
   * @return this builder
   */
  public B energyBudget(EnergyBudget budget, int priority, double minPerMotorAmps) {
    this.minSupplyCurrentPerMotorAmps = Math.max(0.0, minPerMotorAmps);
    return energyBudget(budget, priority);
  }

  /**
   * Sets the disabled-mode neutral coast policy ({@link CoastRequest#ALWAYS_BRAKE}, {@link
   * CoastRequest#AUTOMATIC}, or {@link CoastRequest#ALWAYS_COAST}). Enabled mode always forces the
   * configured active neutral mode.
   *
   * @param coastRequest disabled coast policy
   * @return this builder
   */
  public B coastRequest(CoastRequest coastRequest) {
    this.coastRequest = Objects.requireNonNull(coastRequest, "coastRequest");
    return self();
  }

  /**
   * Sets the motor temperature warning alert threshold, in degrees Celsius (default {@value
   * MechanismMotorConfig#kDefaultTempWarningCelsius} C).
   *
   * @param tempWarningCelsius warning threshold in C
   * @return this builder
   */
  public B tempWarningCelsius(double tempWarningCelsius) {
    this.tempWarningCelsius = Math.max(20.0, tempWarningCelsius);
    return self();
  }

  /**
   * Sets CAN status signal publish frequencies for position and velocity signals, in Hz.
   *
   * @param positionHz position signal frequency in Hz
   * @param velocityHz velocity signal frequency in Hz
   * @return this builder
   */
  public B signalUpdateHz(double positionHz, double velocityHz) {
    this.positionUpdateHz = Math.max(4.0, positionHz);
    this.velocityUpdateHz = Math.max(4.0, velocityHz);
    return self();
  }

  /**
   * Registers an escape-hatch callback invoked on the resolved {@link TalonFXConfiguration} right
   * before it is applied to hardware (for example, to configure ramp rates, Motion Magic Expo, or
   * hardware limit switches).
   *
   * @param customizer callback mutating the resolved {@link TalonFXConfiguration}
   * @return this builder
   */
  public B customizeTalonConfig(Consumer<TalonFXConfiguration> customizer) {
    this.talonCustomizer = customizer;
    return self();
  }
}
