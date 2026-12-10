// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.subsystems.swerve.CoastRequest;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Immutable resolved motor, feedback, current-limit, profile, and energy configuration shared by
 * all default OvertureLib mechanisms.
 */
public final class MechanismMotorConfig {
  /** Default stator current limit per motor, in amps. */
  public static final double kDefaultStatorCurrentLimitAmps = 60.0;

  /** Default supply current limit per motor, in amps. */
  public static final double kDefaultSupplyCurrentLimitAmps = 40.0;

  /** Default minimum per-motor supply current floor during thermal/sag shedding, in amps. */
  public static final double kDefaultMinSupplyCurrentPerMotorAmps = 15.0;

  /** Default motor temperature warning threshold, in degrees Celsius. */
  public static final double kDefaultTempWarningCelsius = 70.0;

  /** Default position status signal update frequency, in Hz. */
  public static final double kDefaultPositionUpdateHz = 100.0;

  /** Default velocity status signal update frequency, in Hz. */
  public static final double kDefaultVelocityUpdateHz = 100.0;

  private final String name;
  private final int leaderCanId;
  private final CANBus canBus;
  private final List<FollowerConfig> followers;
  private final boolean inverted;
  private final NeutralModeValue neutralMode;
  private final boolean enableFOC;
  private final double sensorToMechanismRatio;
  private final CurrentLimitsConfigs currentLimits;
  private final double minSupplyCurrentPerMotorAmps;
  private final Slot0Configs slot0;
  private final MotionMagicConfigs motionMagic;
  private final SoftwareLimitSwitchConfigs softLimits;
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
      GravityTypeValue gravityType,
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
    this.currentLimits = buildCurrentLimits(builder);
    this.minSupplyCurrentPerMotorAmps =
        Math.min(builder.minSupplyCurrentPerMotorAmps, builder.supplyCurrentLimitAmps);
    this.slot0 = buildSlot0(builder, gravityType);
    this.motionMagic = buildMotionMagic(builder);
    this.softLimits =
        buildSoftLimits(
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
   * Builds a fresh Phoenix 6 {@link TalonFXConfiguration} reflecting every setting in this config.
   *
   * @return configured {@link TalonFXConfiguration} ready to apply to leader and followers
   */
  public TalonFXConfiguration toTalonFXConfiguration() {
    TalonFXConfiguration cfg =
        new TalonFXConfiguration()
            .withMotorOutput(buildMotorOutput())
            .withFeedback(buildFeedback())
            .withCurrentLimits(copyCurrentLimits(currentLimits))
            .withSlot0(copySlot0(slot0))
            .withMotionMagic(copyMotionMagic(motionMagic))
            .withSoftwareLimitSwitch(copySoftLimits(softLimits));
    if (talonCustomizer != null) {
      talonCustomizer.accept(cfg);
    }
    return cfg;
  }

  /** Builds {@link MotorOutputConfigs} from inversion and neutral-mode settings. */
  private MotorOutputConfigs buildMotorOutput() {
    return new MotorOutputConfigs()
        .withNeutralMode(neutralMode)
        .withInverted(
            inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive);
  }

  /** Builds {@link FeedbackConfigs} from ratio and optional fused/remote CANcoder. */
  private FeedbackConfigs buildFeedback() {
    FeedbackConfigs fb = new FeedbackConfigs().withSensorToMechanismRatio(sensorToMechanismRatio);
    if (absoluteEncoder != null) {
      if (absoluteEncoder.mode() == AbsoluteEncoderConfig.FeedbackMode.FUSED_CANCODER) {
        fb.withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
            .withFeedbackRemoteSensorID(absoluteEncoder.canCoder().CanCoderId)
            .withRotorToSensorRatio(absoluteEncoder.rotorToSensorRatio())
            .withSensorToMechanismRatio(absoluteEncoder.sensorToMechanismRatio());
      } else if (absoluteEncoder.mode() == AbsoluteEncoderConfig.FeedbackMode.REMOTE_CANCODER) {
        fb.withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder)
            .withFeedbackRemoteSensorID(absoluteEncoder.canCoder().CanCoderId)
            .withSensorToMechanismRatio(absoluteEncoder.sensorToMechanismRatio());
      }
    }
    return fb;
  }

  /** Builds {@link CurrentLimitsConfigs} from builder stator and supply limits. */
  private static CurrentLimitsConfigs buildCurrentLimits(MechanismBuilder<?> builder) {
    CurrentLimitsConfigs limits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(builder.statorCurrentLimitAmps > 0.0)
            .withStatorCurrentLimit(builder.statorCurrentLimitAmps)
            .withSupplyCurrentLimitEnable(builder.supplyCurrentLimitAmps > 0.0)
            .withSupplyCurrentLimit(builder.supplyCurrentLimitAmps);
    if (builder.supplyCurrentLowerLimitAmps > 0.0 && builder.supplyCurrentLowerTimeSec > 0.0) {
      limits
          .withSupplyCurrentLowerLimit(
              Math.min(builder.supplyCurrentLowerLimitAmps, builder.supplyCurrentLimitAmps))
          .withSupplyCurrentLowerTime(builder.supplyCurrentLowerTimeSec);
    }
    return limits;
  }

  /** Builds {@link Slot0Configs} from builder PID/FF gains and optional gravity type. */
  private static Slot0Configs buildSlot0(
      MechanismBuilder<?> builder, GravityTypeValue gravityType) {
    Slot0Configs cfg =
        new Slot0Configs()
            .withKP(builder.kP)
            .withKI(builder.kI)
            .withKD(builder.kD)
            .withKS(builder.kS)
            .withKV(builder.kV)
            .withKG(builder.kG)
            .withKA(builder.kA);
    if (gravityType != null) {
      cfg.withGravityType(gravityType);
    }
    return cfg;
  }

  /** Builds {@link MotionMagicConfigs} from builder cruise velocity, acceleration, and jerk. */
  private static MotionMagicConfigs buildMotionMagic(MechanismBuilder<?> builder) {
    return new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(builder.motionMagicCruiseVelocity)
        .withMotionMagicAcceleration(builder.motionMagicAcceleration)
        .withMotionMagicJerk(builder.motionMagicJerk);
  }

  /** Builds {@link SoftwareLimitSwitchConfigs} from soft-limit enable flags and thresholds. */
  private static SoftwareLimitSwitchConfigs buildSoftLimits(
      boolean fwdEnable, double fwdUnits, boolean revEnable, double revUnits) {
    return new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitEnable(fwdEnable)
        .withForwardSoftLimitThreshold(fwdUnits)
        .withReverseSoftLimitEnable(revEnable)
        .withReverseSoftLimitThreshold(revUnits);
  }

  /** Defensively copies {@link CurrentLimitsConfigs}. */
  private static CurrentLimitsConfigs copyCurrentLimits(CurrentLimitsConfigs src) {
    return new CurrentLimitsConfigs()
        .withStatorCurrentLimitEnable(src.StatorCurrentLimitEnable)
        .withStatorCurrentLimit(src.StatorCurrentLimit)
        .withSupplyCurrentLimitEnable(src.SupplyCurrentLimitEnable)
        .withSupplyCurrentLimit(src.SupplyCurrentLimit)
        .withSupplyCurrentLowerLimit(src.SupplyCurrentLowerLimit)
        .withSupplyCurrentLowerTime(src.SupplyCurrentLowerTime);
  }

  /** Defensively copies {@link Slot0Configs}. */
  private static Slot0Configs copySlot0(Slot0Configs src) {
    return new Slot0Configs()
        .withKP(src.kP)
        .withKI(src.kI)
        .withKD(src.kD)
        .withKS(src.kS)
        .withKV(src.kV)
        .withKG(src.kG)
        .withKA(src.kA)
        .withGravityType(src.GravityType);
  }

  /** Defensively copies {@link MotionMagicConfigs}. */
  private static MotionMagicConfigs copyMotionMagic(MotionMagicConfigs src) {
    return new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(src.MotionMagicCruiseVelocity)
        .withMotionMagicAcceleration(src.MotionMagicAcceleration)
        .withMotionMagicJerk(src.MotionMagicJerk);
  }

  /** Defensively copies {@link SoftwareLimitSwitchConfigs}. */
  private static SoftwareLimitSwitchConfigs copySoftLimits(SoftwareLimitSwitchConfigs src) {
    return new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitEnable(src.ForwardSoftLimitEnable)
        .withForwardSoftLimitThreshold(src.ForwardSoftLimitThreshold)
        .withReverseSoftLimitEnable(src.ReverseSoftLimitEnable)
        .withReverseSoftLimitThreshold(src.ReverseSoftLimitThreshold);
  }

  /**
   * Returns the human-readable mechanism name used for logging, alerts, and {@link EnergyBudget}.
   *
   * @return mechanism display name
   */
  public String name() {
    return name;
  }

  /**
   * Returns the leader TalonFX CAN ID.
   *
   * @return leader CAN device ID
   */
  public int leaderCanId() {
    return leaderCanId;
  }

  /**
   * Returns the CAN bus hosting this mechanism's motors and encoders.
   *
   * @return CAN bus handle
   */
  public CANBus canBus() {
    return canBus;
  }

  /**
   * Returns the immutable list of mechanically linked follower motors.
   *
   * @return follower configurations
   */
  public List<FollowerConfig> followers() {
    return followers;
  }

  /**
   * Returns the total number of motors (leader plus all followers).
   *
   * @return total motor count
   */
  public int motorCount() {
    return 1 + followers.size();
  }

  /**
   * Returns whether Phoenix Pro FOC is enabled on control requests.
   *
   * @return {@code true} if FOC is enabled
   */
  public boolean enableFOC() {
    return enableFOC;
  }

  /**
   * Returns the configured sensor-to-mechanism ratio.
   *
   * @return sensor rotations per mechanism unit
   */
  public double sensorToMechanismRatio() {
    return sensorToMechanismRatio;
  }

  /**
   * Returns the nominal per-motor supply current limit, in amps.
   *
   * @return nominal per-motor supply limit in amps
   */
  public double supplyCurrentLimitAmps() {
    return currentLimits.SupplyCurrentLimit;
  }

  /**
   * Returns the minimum per-motor supply current floor used when {@link EnergyBudget} throttles
   * this mechanism, in amps.
   *
   * @return minimum per-motor supply floor in amps
   */
  public double minSupplyCurrentPerMotorAmps() {
    return minSupplyCurrentPerMotorAmps;
  }

  /**
   * Returns the configured Motion Magic cruise velocity in mechanism units per second.
   *
   * @return Motion Magic cruise velocity
   */
  public double motionMagicCruiseVelocity() {
    return motionMagic.MotionMagicCruiseVelocity;
  }

  /**
   * Returns the configured Motion Magic acceleration in mechanism units per second squared.
   *
   * @return Motion Magic acceleration
   */
  public double motionMagicAcceleration() {
    return motionMagic.MotionMagicAcceleration;
  }

  /**
   * Returns the configured Motion Magic jerk in mechanism units per second cubed.
   *
   * @return Motion Magic jerk
   */
  public double motionMagicJerk() {
    return motionMagic.MotionMagicJerk;
  }

  /**
   * Returns the optional single-CANcoder configuration, or {@code null} if none is attached.
   *
   * @return optional {@link AbsoluteEncoderConfig}, or {@code null}
   */
  public AbsoluteEncoderConfig absoluteEncoder() {
    return absoluteEncoder;
  }

  /**
   * Returns the optional {@link EnergyBudget} to auto-register with at construction, or {@code
   * null}.
   *
   * @return optional {@link EnergyBudget}, or {@code null}
   */
  public EnergyBudget energyBudget() {
    return energyBudget;
  }

  /**
   * Returns the priority tier used when auto-registering with {@link EnergyBudget}.
   *
   * @return energy priority tier (lower value = higher priority)
   */
  public int energyPriority() {
    return energyPriority;
  }

  /**
   * Returns the initial disabled neutral-mode {@link CoastRequest} policy.
   *
   * @return disabled coast policy request
   */
  public CoastRequest coastRequest() {
    return coastRequest;
  }

  /**
   * Returns the motor temperature warning threshold in degrees Celsius.
   *
   * @return temperature warning threshold in C
   */
  public double tempWarningCelsius() {
    return tempWarningCelsius;
  }

  /**
   * Returns the configured CAN update frequency for position feedback signals, in Hz.
   *
   * @return position signal update frequency in Hz
   */
  public double positionUpdateHz() {
    return positionUpdateHz;
  }

  /**
   * Returns the configured CAN update frequency for velocity feedback signals, in Hz.
   *
   * @return velocity signal update frequency in Hz
   */
  public double velocityUpdateHz() {
    return velocityUpdateHz;
  }

  /** Validates that a positive numeric ratio or parameter is finite and greater than zero. */
  private static double validatePositive(String label, double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(label + " must be positive: " + value);
    }
    return value;
  }
}
