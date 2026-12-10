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
 * Shared configuration builder inherited by every OvertureLib default mechanism ({@link
 * ElevatorMechanism}, {@link ArmMechanism}, {@link TurretMechanism}, {@link FlywheelMechanism}, and
 * {@link RollerMechanism}).
 *
 * <p>Every method returns the builder itself so you can chain settings together cleanly in one
 * readable block (a <em>fluent builder</em>). All five mechanism types share these exact methods
 * for followers, motor direction, neutral mode, FOC, PID and feedforward gains, Motion Magic
 * profiles, current limits, {@link EnergyBudget} power sharing, disabled coasting, overheat alerts,
 * and CAN signal rates.
 *
 * @param <B> concrete builder type returned for method chaining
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
   * Initializes common mechanism settings with defaults tailored to the mechanism type (for
   * example, Brake mode for elevators/arms/turrets and Coast mode for flywheels/rollers).
   *
   * @param name unique display name for this mechanism (used for {@code /<Name>/...} telemetry
   *     logs, Driver Station alerts, and {@link EnergyBudget})
   * @param leaderCanId CAN bus ID number of the main (leader) TalonFX motor
   * @param canBus CAN bus where this mechanism's motors and encoders are wired (for example, {@code
   *     new CANBus("rio")} or {@code new CANBus("OverCANivore")})
   * @param defaultNeutralMode default motor neutral mode ({@code Brake} holds position at 0 V;
   *     {@code Coast} spins freely at 0 V)
   * @param defaultCoastRequest default disabled-mode coast policy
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
   * Returns {@code this} typed as the subclass builder so chained calls keep access to
   * mechanism-specific methods.
   *
   * @return this concrete builder instance
   */
  protected abstract B self();

  /**
   * Adds an extra <em>follower</em> TalonFX motor bolted to the same shaft or gearbox as the leader
   * motor on the same CAN bus. The follower automatically mirrors the leader's output and shares
   * current-limit protection and disconnect alerts.
   *
   * @param canId CAN bus ID of the follower TalonFX
   * @param opposed {@code true} if mounted facing opposite the leader so it must spin the reverse
   *     way to push together; {@code false} if mounted facing the same way
   * @return this builder
   */
  public B addFollower(int canId, boolean opposed) {
    followers.add(new FollowerConfig(canId, opposed));
    return self();
  }

  /**
   * Adds a mechanically linked follower motor using a {@link FollowerConfig} descriptor (for
   * example, {@code FollowerConfig.opposed(23)}).
   *
   * @param follower follower CAN ID and spin alignment
   * @return this builder
   */
  public B addFollower(FollowerConfig follower) {
    followers.add(Objects.requireNonNull(follower, "follower"));
    return self();
  }

  /**
   * Flips which spin direction counts as positive for the leader motor (and its followers). Set
   * {@code true} if commanding a positive voltage moves your elevator down instead of up, or spins
   * your arm/flywheel backwards ({@code false} = counter-clockwise positive when looking at the
   * shaft face; {@code true} = clockwise positive).
   *
   * @param inverted {@code true} to invert positive direction (clockwise positive)
   * @return this builder
   */
  public B inverted(boolean inverted) {
    this.inverted = inverted;
    return self();
  }

  /**
   * Sets the motor's <em>neutral mode</em> -- how the motor acts when commanded to 0 volts. {@code
   * Brake} electrically resists spinning so the mechanism stays put (best for elevators, arms,
   * wrists, turrets, and indexers); {@code Coast} lets the shaft spin freely with minimal drag
   * (best for fast flywheels and intake rollers so gearboxes do not take shock loads).
   *
   * @param neutralMode {@code NeutralModeValue.Brake} or {@code NeutralModeValue.Coast}
   * @return this builder
   */
  public B neutralMode(NeutralModeValue neutralMode) {
    this.neutralMode = Objects.requireNonNull(neutralMode, "neutralMode");
    return self();
  }

  /**
   * Turns Phoenix Pro <em>FOC</em> (<em>Field-Oriented Control</em>) on or off (on by default). FOC
   * is an upgraded motor control commutation mode that gives Kraken and Falcon motors slightly more
   * torque and smoother efficiency.
   *
   * @param enableFOC {@code true} to enable FOC on all motor commands
   * @return this builder
   */
  public B enableFOC(boolean enableFOC) {
    this.enableFOC = enableFOC;
    return self();
  }

  /**
   * Sets the Slot0 <em>PID</em> feedback controller gains. A PID controller continuously watches
   * the difference between the target and the real sensor reading (the <em>error</em>) and adjusts
   * motor voltage to shrink that error to zero:
   *
   * <ul>
   *   <li>{@code kP} (<em>Proportional</em>): pushes harder the farther you are from the target.
   *       Start here when tuning -- too small feels sluggish, too big causes oscillation/shaking.
   *   <li>{@code kI} (<em>Integral</em>): slowly adds extra push over time if a steady load leaves
   *       a small leftover error. Usually leave at {@code 0.0} unless needed.
   *   <li>{@code kD} (<em>Derivative</em>): acts like a shock absorber that pushes back against
   *       fast changes in error, damping out overshoot and bounce as the mechanism arrives.
   * </ul>
   *
   * @param kP proportional gain (volts per unit of error)
   * @param kI integral gain (volts per unit-second of accumulated error)
   * @param kD derivative gain (volts per unit/sec of error rate)
   * @return this builder
   */
  public B pid(double kP, double kI, double kD) {
    this.kP = kP;
    this.kI = kI;
    this.kD = kD;
    return self();
  }

  /**
   * Sets Slot0 <em>feedforward</em> gains for mechanisms without gravity load (turrets, flywheels,
   * rollers, or lightweight hoods). While PID reacts <em>after</em> an error appears, feedforward
   * predicts the voltage the motor needs <em>ahead of time</em> so tracking is fast and crisp:
   *
   * <ul>
   *   <li>{@code kS} (<em>Static friction</em>): the tiny voltage needed just to overcome friction
   *       and start moving from rest.
   *   <li>{@code kV} (<em>Velocity</em>): the volts needed per unit of steady speed (for example,
   *       volts per rotation/sec) to keep cruising without slowing down.
   * </ul>
   *
   * @param kS static friction feedforward in volts
   * @param kV velocity feedforward in volts per mechanism unit/sec
   * @return this builder
   */
  public B feedforward(double kS, double kV) {
    this.kS = kS;
    this.kV = kV;
    return self();
  }

  /**
   * Sets Slot0 <em>feedforward</em> gains including <em>gravity compensation</em> ({@code kG}) for
   * mechanisms lifted against gravity (elevators and arms).
   *
   * <ul>
   *   <li>{@code kS} (<em>Static friction</em>): minimum volts to overcome friction and start
   *       moving.
   *   <li>{@code kV} (<em>Velocity</em>): volts per unit of steady cruise speed.
   *   <li>{@code kG} (<em>Gravity</em>): steady volts needed just to hold the mechanism still
   *       against gravity (applied constantly on elevators via {@code Elevator_Static}, or scaled
   *       by {@code cos(angle)} on arms via {@code Arm_Cosine} where 0 deg is horizontal).
   * </ul>
   *
   * @param kS static friction feedforward in volts
   * @param kV velocity feedforward in volts per mechanism unit/sec
   * @param kG gravity-holding feedforward in volts
   * @return this builder
   */
  public B feedforward(double kS, double kV, double kG) {
    this.kS = kS;
    this.kV = kV;
    this.kG = kG;
    return self();
  }

  /**
   * Sets Slot0 <em>acceleration feedforward</em> ({@code kA}), which adds extra voltage while a
   * Motion Magic profile is speeding up or slowing down heavy inertia (measured by SysId; leave at
   * {@code 0.0} if not characterized).
   *
   * @param kA acceleration feedforward in volts per mechanism unit/sec^2
   * @return this builder
   */
  public B kA(double kA) {
    this.kA = kA;
    return self();
  }

  /**
   * Configures <em>Motion Magic</em> smooth speed profiling (a <em>trapezoidal velocity
   * profile</em>). Instead of snapping straight to a new target at full power, the motor ramps
   * smoothly up at {@code acceleration}, cruises at {@code cruiseVelocity}, and ramps down smoothly
   * into the target so mechanisms move fast without slamming or jerking the robot.
   *
   * <p>Units match the mechanism: meters/s and meters/s^2 for {@link ElevatorMechanism}, or
   * mechanism rotations/s and rotations/s^2 for angular axes (arms and turrets also offer {@code
   * motionMagicDegrees} if you prefer deg/s).
   *
   * @param cruiseVelocity top cruising speed in mechanism units per second
   * @param acceleration ramp-up and slowdown rate in mechanism units per second squared
   * @return this builder
   */
  public B motionMagic(double cruiseVelocity, double acceleration) {
    return motionMagic(cruiseVelocity, acceleration, 0.0);
  }

  /**
   * Configures <em>Motion Magic</em> smooth speed profiling with optional <em>jerk</em> limiting
   * (an <em>S-curve profile</em>). Jerk is how fast acceleration itself changes; setting a positive
   * jerk rounds off the sharp corners at the start and end of acceleration so tall elevators or
   * heavy arms start and stop even more gently. Pass {@code 0.0} for a standard trapezoidal ramp.
   *
   * @param cruiseVelocity top cruising speed in mechanism units per second
   * @param acceleration maximum acceleration in mechanism units per second squared
   * @param jerk maximum rate of change of acceleration in mechanism units per second cubed ({@code
   *     0.0} disables jerk limiting)
   * @return this builder
   */
  public B motionMagic(double cruiseVelocity, double acceleration, double jerk) {
    this.motionMagicCruiseVelocity = Math.max(0.0, cruiseVelocity);
    this.motionMagicAcceleration = Math.max(0.0, acceleration);
    this.motionMagicJerk = Math.max(0.0, jerk);
    return self();
  }

  /**
   * Sets per-motor electrical current limits in amps to protect both your hardware and the robot
   * battery:
   *
   * <ul>
   *   <li><strong>Stator current ({@code statorAmps}):</strong> current flowing inside the motor
   *       windings. Directly controls motor torque and heat -- lowering it protects gears, belts,
   *       and prevents overheating when jammed.
   *   <li><strong>Supply current ({@code supplyAmps}):</strong> current pulled out of the robot
   *       battery through the PDH. Limiting it prevents battery voltage dips (<em>brownouts</em>,
   *       where the roboRIO reboots) and keeps the 120 A main breaker from tripping.
   * </ul>
   *
   * @param statorAmps per-motor stator (torque/heat) current limit in amps
   * @param supplyAmps per-motor nominal supply (battery) current limit in amps
   * @return this builder
   */
  public B currentLimitsAmps(double statorAmps, double supplyAmps) {
    this.statorCurrentLimitAmps = Math.max(0.0, statorAmps);
    this.supplyCurrentLimitAmps = Math.max(0.0, supplyAmps);
    return self();
  }

  /**
   * Configures Phoenix 6's two-stage supply current limit: lets the motor pull up to the peak
   * supply limit briefly for fast punch, then automatically steps down to {@code lowerAmps} if high
   * draw lasts longer than {@code lowerTimeSec} seconds (saving battery and breaker heat during
   * stalls).
   *
   * @param lowerAmps sustained lower supply current ceiling in amps
   * @param lowerTimeSec how long (in seconds) peak supply draw may last before stepping down
   * @return this builder
   */
  public B supplyCurrentLowerLimit(double lowerAmps, double lowerTimeSec) {
    this.supplyCurrentLowerLimitAmps = Math.max(0.0, lowerAmps);
    this.supplyCurrentLowerTimeSec = Math.max(0.0, lowerTimeSec);
    return self();
  }

  /**
   * Sets the lowest per-motor supply current limit (the <em>floor</em>) that {@link EnergyBudget}
   * is ever allowed to throttle this mechanism down to when the battery sags or the 120 A main
   * breaker gets hot. Even under heavy load, this mechanism is guaranteed at least this many amps
   * per motor so it never loses holding power.
   *
   * @param minPerMotorAmps guaranteed minimum supply current per motor, in amps
   * @return this builder
   */
  public B minSupplyCurrentPerMotorAmps(double minPerMotorAmps) {
    this.minSupplyCurrentPerMotorAmps = Math.max(0.0, minPerMotorAmps);
    return self();
  }

  /**
   * Automatically registers this mechanism with the robot's whole-robot {@link EnergyBudget} power
   * manager during construction so lower-priority mechanisms shed battery current first if the
   * battery sags or the main breaker warms up. Also reports live motor current every tick.
   *
   * <p>If your {@code SwerveChassis} is constructed <em>after</em> this mechanism, call {@link
   * BaseMechanism#registerWithEnergyBudget(EnergyBudget, int)} inside {@code RobotContainer}
   * instead.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator (typically {@code
   *     chassis.getEnergyBudget()})
   * @param priority priority tier -- lower numbers are more important and stay at full power longer
   *     (for example, {@link EnergyBudget#kPriorityCritical} for shooters/elevators, {@link
   *     EnergyBudget#kPriorityAuxiliary} for indexers/pivots, {@link
   *     EnergyBudget#kPriorityDrivetrain} for drive)
   * @return this builder
   */
  public B energyBudget(EnergyBudget budget, int priority) {
    this.energyBudget = Objects.requireNonNull(budget, "budget");
    this.energyPriority = priority;
    return self();
  }

  /**
   * Automatically registers this mechanism with {@link EnergyBudget} at {@code priority} while also
   * setting the guaranteed per-motor minimum supply floor {@code minPerMotorAmps} in one call.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (lower number = higher priority, protected longer)
   * @param minPerMotorAmps guaranteed minimum supply current per motor under shedding, in amps
   * @return this builder
   */
  public B energyBudget(EnergyBudget budget, int priority, double minPerMotorAmps) {
    this.minSupplyCurrentPerMotorAmps = Math.max(0.0, minPerMotorAmps);
    return energyBudget(budget, priority);
  }

  /**
   * Chooses whether motors switch to <em>Coast</em> (free-spinning for easy hand movement in the
   * pit) while the robot is disabled. When the robot is enabled, active control ALWAYS restores the
   * configured {@link #neutralMode(NeutralModeValue)} so mechanisms never lose braking during a
   * match.
   *
   * @param coastRequest {@link CoastRequest#ALWAYS_BRAKE}, {@link CoastRequest#AUTOMATIC} (coasts
   *     0.5 s after coming to rest while disabled), or {@link CoastRequest#ALWAYS_COAST}
   * @return this builder
   */
  public B coastRequest(CoastRequest coastRequest) {
    this.coastRequest = Objects.requireNonNull(coastRequest, "coastRequest");
    return self();
  }

  /**
   * Sets the motor temperature (in degrees Celsius) that triggers a Driver Station overheat warning
   * alert (default {@value MechanismMotorConfig#kDefaultTempWarningCelsius} C).
   *
   * @param tempWarningCelsius temperature warning threshold in degrees Celsius (minimum 20 C)
   * @return this builder
   */
  public B tempWarningCelsius(double tempWarningCelsius) {
    this.tempWarningCelsius = Math.max(20.0, tempWarningCelsius);
    return self();
  }

  /**
   * Sets how many times per second (in <em>hertz</em>, Hz) the motor controller publishes fresh
   * position and velocity readings over the CAN bus (default 100 Hz = every 10 ms). Lower rates
   * save CAN bus bandwidth on simple rollers; higher rates give crisper feedback on fast turrets.
   *
   * @param positionHz position publish rate in Hz (minimum 4 Hz)
   * @param velocityHz velocity publish rate in Hz (minimum 4 Hz)
   * @return this builder
   */
  public B signalUpdateHz(double positionHz, double velocityHz) {
    this.positionUpdateHz = Math.max(4.0, positionHz);
    this.velocityUpdateHz = Math.max(4.0, velocityHz);
    return self();
  }

  /**
   * Optional escape hatch that lets advanced users edit the final Phoenix 6 {@link
   * TalonFXConfiguration} directly right before it is sent to the motors (for example, to add
   * closed-loop voltage ramp rates, Motion Magic Expo, or physical limit switches).
   *
   * @param customizer callback receiving the resolved {@link TalonFXConfiguration} to modify
   * @return this builder
   */
  public B customizeTalonConfig(Consumer<TalonFXConfiguration> customizer) {
    this.talonCustomizer = customizer;
    return self();
  }
}
