// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Immutable (read-only), vendor-free snapshot of all motor, sensor, PID/feedforward, Motion Magic,
 * soft-limit, current-limit, and energy-budget settings built by {@link MechanismBuilder}.
 *
 * <p>Students do not construct this directly; each mechanism's {@code Config.builder(...).build()}
 * creates one and passes it across {@link MechanismIO}, where {@link PhoenixMechanismIO} translates
 * these values into Phoenix 6 configurations and applies any optional customizer escape hatch.
 */
public final class MechanismMotorConfig {
  /** Library-owned gravity compensation profile translated by {@link PhoenixMechanismIO}. */
  enum GravityCompensation {
    /** No gravity compensation term. */
    NONE,
    /** Constant vertical gravity compensation for linear elevators. */
    ELEVATOR_STATIC,
    /** Cosine-scaled gravity compensation for pivoting arms (0 deg = horizontal). */
    ARM_COSINE
  }

  /** Default per-motor stator (torque/heat) current limit, in amps. */
  public static final double kDefaultStatorCurrentLimitAmps = 60.0;

  /** Default per-motor supply (battery) current limit, in amps. */
  public static final double kDefaultSupplyCurrentLimitAmps = 40.0;

  /**
   * Default lowest per-motor supply current floor allowed when {@link EnergyBudget} throttles a
   * mechanism under battery sag or breaker heat, in amps.
   */
  public static final double kDefaultMinSupplyCurrentPerMotorAmps = 15.0;

  /** Default motor temperature threshold (in degrees Celsius) that raises an overheat alert. */
  public static final double kDefaultTempWarningCelsius = 70.0;

  /** Default rate (in Hz) at which motor position readings are published over CAN. */
  public static final double kDefaultPositionUpdateHz = 100.0;

  /** Default rate (in Hz) at which motor velocity readings are published over CAN. */
  public static final double kDefaultVelocityUpdateHz = 100.0;

  /** Private immutable bundle of current limits and energy floor. */
  private record CurrentLimits(
      double statorAmps,
      double supplyAmps,
      double lowerSupplyAmps,
      double lowerSupplyTimeSec,
      double minSupplyPerMotorAmps) {
    /** Builds validated current limits from {@code b}. */
    static CurrentLimits from(MechanismBuilder<?> b) {
      double lower =
          (b.supplyCurrentLowerLimitAmps > 0.0 && b.supplyCurrentLowerTimeSec > 0.0)
              ? Math.min(b.supplyCurrentLowerLimitAmps, b.supplyCurrentLimitAmps)
              : 0.0;
      double lowerTime = lower > 0.0 ? b.supplyCurrentLowerTimeSec : 0.0;
      double minSupply = Math.min(b.minSupplyCurrentPerMotorAmps, b.supplyCurrentLimitAmps);
      return new CurrentLimits(
          b.statorCurrentLimitAmps, b.supplyCurrentLimitAmps, lower, lowerTime, minSupply);
    }
  }

  /** Private immutable bundle of Slot 0 PID and feedforward gains. */
  private record Gains(
      double kP, double kI, double kD, double kS, double kV, double kG, double kA) {
    /** Builds gains snapshot from {@code b}. */
    static Gains from(MechanismBuilder<?> b) {
      return new Gains(b.kP, b.kI, b.kD, b.kS, b.kV, b.kG, b.kA);
    }
  }

  /** Private immutable bundle of Motion Magic profile limits. */
  private record MotionProfile(double cruiseVelocity, double acceleration, double jerk) {
    /** Builds profile snapshot from {@code b}. */
    static MotionProfile from(MechanismBuilder<?> b) {
      return new MotionProfile(
          b.motionMagicCruiseVelocity, b.motionMagicAcceleration, b.motionMagicJerk);
    }
  }

  /** Private immutable bundle of forward/reverse software limit switch bounds. */
  private record SoftLimits(
      boolean forwardEnabled, double forwardUnits, boolean reverseEnabled, double reverseUnits) {}

  private final String name;
  private final int leaderCanId;
  private final CANBus canBus;
  private final List<FollowerConfig> followers;
  private final boolean inverted;
  private final NeutralMode neutralMode;
  private final boolean enableFOC;
  private final double sensorToMechanismRatio;
  private final GravityCompensation gravityCompensation;
  private final CurrentLimits currentLimits;
  private final Gains gains;
  private final MotionProfile motionProfile;
  private final SoftLimits softLimits;
  private final AbsoluteEncoderConfig absoluteEncoder;
  private final EnergyBudget energyBudget;
  private final int energyPriority;
  private final CoastRequest coastRequest;
  private final double tempWarningCelsius;
  private final double positionUpdateHz;
  private final double velocityUpdateHz;
  private final Consumer<TalonFXConfiguration> talonCustomizer;

  /** Package-private constructor populated by {@link MechanismBuilder}. */
  MechanismMotorConfig(
      MechanismBuilder<?> builder,
      double sensorToMechanismRatio,
      GravityCompensation gravityCompensation,
      boolean forwardSoftLimitEnabled,
      double forwardSoftLimitUnits,
      boolean reverseSoftLimitEnabled,
      double reverseSoftLimitUnits,
      AbsoluteEncoderConfig absoluteEncoder) {
    this.name = Objects.requireNonNull(builder.name, "name");
    this.leaderCanId = builder.leaderCanId;
    this.canBus = Objects.requireNonNull(builder.canBus, "canBus");
    this.followers = List.copyOf(builder.followers);
    this.inverted = builder.inverted;
    this.neutralMode = Objects.requireNonNull(builder.neutralMode, "neutralMode");
    this.enableFOC = builder.enableFOC;
    this.sensorToMechanismRatio =
        validatePositive("sensorToMechanismRatio", sensorToMechanismRatio);
    this.gravityCompensation =
        gravityCompensation != null ? gravityCompensation : GravityCompensation.NONE;
    this.currentLimits = CurrentLimits.from(builder);
    this.gains = Gains.from(builder);
    this.motionProfile = MotionProfile.from(builder);
    this.softLimits =
        new SoftLimits(
            forwardSoftLimitEnabled,
            forwardSoftLimitUnits,
            reverseSoftLimitEnabled,
            reverseSoftLimitUnits);
    this.absoluteEncoder = absoluteEncoder;
    this.energyBudget = builder.energyBudget;
    this.energyPriority = builder.energyPriority;
    this.coastRequest = Objects.requireNonNull(builder.coastRequest, "coastRequest");
    this.tempWarningCelsius = builder.tempWarningCelsius;
    this.positionUpdateHz = builder.positionUpdateHz;
    this.velocityUpdateHz = builder.velocityUpdateHz;
    this.talonCustomizer = builder.talonCustomizer;
  }

  /**
   * Returns whether positive direction is inverted (clockwise positive).
   *
   * @return {@code true} if inverted
   */
  public boolean inverted() {
    return inverted;
  }

  /**
   * Returns the configured active motor neutral mode ({@link NeutralMode#BRAKE} or {@link
   * NeutralMode#COAST}).
   *
   * @return active neutral mode
   */
  public NeutralMode neutralMode() {
    return neutralMode;
  }

  /** Package-private gravity compensation profile used by {@link PhoenixMechanismIO}. */
  GravityCompensation gravityCompensation() {
    return gravityCompensation;
  }

  /**
   * Returns the per-motor stator (torque/heat) current limit, in amps.
   *
   * @return stator current limit in amps
   */
  public double statorCurrentLimitAmps() {
    return currentLimits.statorAmps();
  }

  /**
   * Returns the sustained two-stage lower supply current ceiling, in amps ({@code 0.0} if unused).
   *
   * @return lower supply current limit in amps
   */
  public double supplyCurrentLowerLimitAmps() {
    return currentLimits.lowerSupplyAmps();
  }

  /**
   * Returns the duration before stepping down to the lower supply current ceiling, in seconds.
   *
   * @return lower supply current time in seconds
   */
  public double supplyCurrentLowerTimeSec() {
    return currentLimits.lowerSupplyTimeSec();
  }

  /**
   * Returns the Slot 0 proportional gain ({@code kP}).
   *
   * @return proportional gain
   */
  public double kP() {
    return gains.kP();
  }

  /**
   * Returns the Slot 0 integral gain ({@code kI}).
   *
   * @return integral gain
   */
  public double kI() {
    return gains.kI();
  }

  /**
   * Returns the Slot 0 derivative gain ({@code kD}).
   *
   * @return derivative gain
   */
  public double kD() {
    return gains.kD();
  }

  /**
   * Returns the Slot 0 static friction feedforward gain ({@code kS}).
   *
   * @return static friction feedforward in volts
   */
  public double kS() {
    return gains.kS();
  }

  /**
   * Returns the Slot 0 velocity feedforward gain ({@code kV}).
   *
   * @return velocity feedforward
   */
  public double kV() {
    return gains.kV();
  }

  /**
   * Returns the Slot 0 gravity feedforward gain ({@code kG}).
   *
   * @return gravity feedforward in volts
   */
  public double kG() {
    return gains.kG();
  }

  /**
   * Returns the Slot 0 acceleration feedforward gain ({@code kA}).
   *
   * @return acceleration feedforward
   */
  public double kA() {
    return gains.kA();
  }

  /**
   * Returns whether the forward software limit switch is enabled.
   *
   * @return {@code true} when forward soft limit is active
   */
  public boolean forwardSoftLimitEnabled() {
    return softLimits.forwardEnabled();
  }

  /**
   * Returns the forward software limit threshold in mechanism units.
   *
   * @return forward soft limit threshold
   */
  public double forwardSoftLimitUnits() {
    return softLimits.forwardUnits();
  }

  /**
   * Returns whether the reverse software limit switch is enabled.
   *
   * @return {@code true} when reverse soft limit is active
   */
  public boolean reverseSoftLimitEnabled() {
    return softLimits.reverseEnabled();
  }

  /**
   * Returns the reverse software limit threshold in mechanism units.
   *
   * @return reverse soft limit threshold
   */
  public double reverseSoftLimitUnits() {
    return softLimits.reverseUnits();
  }

  /** Package-private optional Phoenix 6 escape-hatch customizer callback. */
  Consumer<TalonFXConfiguration> talonCustomizer() {
    return talonCustomizer;
  }

  /**
   * Returns the mechanism's display name (used in {@code /<Name>/...} telemetry logs, Driver
   * Station alerts, and {@link EnergyBudget}).
   *
   * @return mechanism display name
   */
  public String name() {
    return name;
  }

  /**
   * Returns the CAN bus ID of the main (leader) TalonFX motor.
   *
   * @return leader CAN device ID
   */
  public int leaderCanId() {
    return leaderCanId;
  }

  /**
   * Returns the CAN bus where this mechanism's motors and encoders are wired.
   *
   * @return CAN bus handle
   */
  public CANBus canBus() {
    return canBus;
  }

  /**
   * Returns the read-only list of extra follower motors bolted to the same shaft/gearbox.
   *
   * @return immutable list of follower configurations
   */
  public List<FollowerConfig> followers() {
    return followers;
  }

  /**
   * Returns the total number of motors driving this mechanism (1 leader plus all followers).
   *
   * @return total motor count
   */
  public int motorCount() {
    return 1 + followers.size();
  }

  /**
   * Returns whether Phoenix Pro <em>FOC</em> (<em>Field-Oriented Control</em>, higher peak torque
   * and efficiency) is turned on for control requests.
   *
   * @return {@code true} if FOC is enabled
   */
  public boolean enableFOC() {
    return enableFOC;
  }

  /**
   * Returns how many sensor rotations equal 1 mechanism unit (for example, gear ratio on an arm or
   * rotor rotations per meter on an elevator).
   *
   * @return sensor rotations per mechanism unit
   */
  public double sensorToMechanismRatio() {
    return sensorToMechanismRatio;
  }

  /**
   * Returns the normal per-motor <em>supply current</em> (battery draw) limit, in amps.
   *
   * @return nominal per-motor supply limit in amps
   */
  public double supplyCurrentLimitAmps() {
    return currentLimits.supplyAmps();
  }

  /**
   * Returns the lowest per-motor supply current floor that {@link EnergyBudget} will ever throttle
   * this mechanism down to when the battery sags or the breaker heats up, in amps.
   *
   * @return minimum per-motor supply floor in amps
   */
  public double minSupplyCurrentPerMotorAmps() {
    return currentLimits.minSupplyPerMotorAmps();
  }

  /**
   * Returns the Motion Magic top cruising speed in mechanism units per second (m/s for elevators,
   * mechanism rotations/s for angular axes).
   *
   * @return Motion Magic cruise velocity
   */
  public double motionMagicCruiseVelocity() {
    return motionProfile.cruiseVelocity();
  }

  /**
   * Returns the Motion Magic ramp-up and slowdown acceleration in mechanism units per second
   * squared.
   *
   * @return Motion Magic acceleration
   */
  public double motionMagicAcceleration() {
    return motionProfile.acceleration();
  }

  /**
   * Returns the Motion Magic <em>jerk</em> (how fast acceleration changes for S-curve smoothing;
   * {@code 0.0} means a standard trapezoidal ramp).
   *
   * @return Motion Magic jerk in mechanism units per second cubed
   */
  public double motionMagicJerk() {
    return motionProfile.jerk();
  }

  /**
   * Returns the optional single absolute CANcoder configuration, or {@code null} if this mechanism
   * does not use one.
   *
   * @return optional {@link AbsoluteEncoderConfig}, or {@code null}
   */
  public AbsoluteEncoderConfig absoluteEncoder() {
    return absoluteEncoder;
  }

  /**
   * Returns the optional {@link EnergyBudget} power manager to register with automatically on
   * startup, or {@code null} if registering later in {@code RobotContainer}.
   *
   * @return optional {@link EnergyBudget}, or {@code null}
   */
  public EnergyBudget energyBudget() {
    return energyBudget;
  }

  /**
   * Returns the {@link EnergyBudget} priority tier (lower number = higher priority, protected
   * longer during battery sag or breaker heat).
   *
   * @return energy priority tier
   */
  public int energyPriority() {
    return energyPriority;
  }

  /**
   * Returns the starting disabled-mode {@link CoastRequest} policy (whether motors stay in Brake or
   * Coast while disabled).
   *
   * @return disabled coast policy request
   */
  public CoastRequest coastRequest() {
    return coastRequest;
  }

  /**
   * Returns the motor temperature (in degrees Celsius) that raises an overheat warning alert.
   *
   * @return temperature warning threshold in degrees Celsius
   */
  public double tempWarningCelsius() {
    return tempWarningCelsius;
  }

  /**
   * Returns how often (in Hz) motor position readings are requested over CAN.
   *
   * @return position signal publish rate in Hz
   */
  public double positionUpdateHz() {
    return positionUpdateHz;
  }

  /**
   * Returns how often (in Hz) motor velocity readings are requested over CAN.
   *
   * @return velocity signal publish rate in Hz
   */
  public double velocityUpdateHz() {
    return velocityUpdateHz;
  }

  /** Ensures a gear ratio or physical parameter is finite and strictly greater than zero. */
  private static double validatePositive(String label, double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(label + " must be positive: " + value);
    }
    return value;
  }
}
