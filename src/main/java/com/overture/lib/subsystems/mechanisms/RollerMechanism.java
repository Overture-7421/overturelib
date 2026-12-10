// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.subsystems.swerve.CoastRequest;
import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;

/**
 * Ready-to-use roller subsystem for intake bars, indexers, feeders, kickers, conveyors, and
 * end-effector grabbers.
 *
 * <p>Supports both open-loop voltage control and closed-loop velocity control, gated feeding
 * ({@link #runVoltsWhen(BooleanSupplier, double)}), optional current/velocity game-piece stall
 * detection ({@link StallDetectionConfig}), and automatic {@link
 * com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId wiring.
 */
public class RollerMechanism extends BaseMechanism {
  /** Immutable declarative configuration for {@link RollerMechanism}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final StallDetectionConfig stallDetectionConfig;

    /** Constructs a resolved {@link RollerMechanism} configuration. */
    private Config(MechanismMotorConfig motorConfig, StallDetectionConfig stallDetectionConfig) {
      this.motorConfig = motorConfig;
      this.stallDetectionConfig = stallDetectionConfig;
    }

    /**
     * Starts a fluent builder for a {@link RollerMechanism}.
     *
     * @param name unique mechanism display name (used for telemetry, alerts, and EnergyBudget)
     * @param leaderCanId CAN ID of the leader TalonFX
     * @param canBus CAN bus hosting the roller motors
     * @return new fluent {@link Builder}
     */
    public static Builder builder(String name, int leaderCanId, CANBus canBus) {
      return new Builder(name, leaderCanId, canBus);
    }

    /**
     * Returns the resolved shared motor configuration.
     *
     * @return motor configuration
     */
    public MechanismMotorConfig motorConfig() {
      return motorConfig;
    }

    /**
     * Returns the optional stall / game-piece detection config, or {@code null} if disabled.
     *
     * @return optional {@link StallDetectionConfig}
     */
    public StallDetectionConfig stallDetectionConfig() {
      return stallDetectionConfig;
    }

    /** Fluent builder for {@link RollerMechanism.Config}. */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private StallDetectionConfig stallDetection = null;

      /** Creates a builder defaulting to Coast mode and {@link CoastRequest#ALWAYS_COAST}. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Coast, CoastRequest.ALWAYS_COAST);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the motor-to-roller gear reduction ratio (motor rotor rotations per roller rotation).
       *
       * @param gearRatio positive gear ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Configures debounced stator-current and velocity stall / game-piece detection.
       *
       * @param stallDetection stall detection thresholds and debounce time
       * @return this builder
       */
      public Builder stallDetection(StallDetectionConfig stallDetection) {
        this.stallDetection = stallDetection;
        return this;
      }

      /**
       * Resolves and validates the immutable {@link Config}.
       *
       * @return immutable roller configuration
       */
      public Config build() {
        MechanismMotorConfig motor =
            new MechanismMotorConfig(this, gearRatio, null, false, 0.0, false, 0.0, null);
        return new Config(motor, stallDetection);
      }
    }
  }

  private final Config config;
  private double targetVolts = 0.0;
  private double targetVelocityRps = 0.0;
  private double stallDwellSeconds = 0.0;
  private boolean stalled = false;

  /**
   * Constructs a {@code RollerMechanism} wired to live Phoenix 6 hardware.
   *
   * @param config declarative roller configuration built via {@link Config#builder}
   */
  public RollerMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Package-private constructor injecting IO, clock, and enabled state for unit tests. */
  RollerMechanism(
      Config config, MechanismIO io, DoubleSupplier clockSeconds, BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
  }

  @Override
  public void setVoltage(double volts) {
    targetVolts = Double.isFinite(volts) ? volts : 0.0;
    targetVelocityRps = 0.0;
    super.setVoltage(targetVolts);
  }

  /**
   * Commands closed-loop roller velocity in rotations per second (commanding {@code 0 V} when
   * {@code rps} is zero).
   *
   * @param rps desired roller speed in rotations per second
   */
  public void setVelocityRps(double rps) {
    if (!Double.isFinite(rps) || Math.abs(rps) < 1e-6) {
      targetVelocityRps = 0.0;
      targetVolts = 0.0;
      io.setVoltage(0.0);
      return;
    }
    targetVelocityRps = rps;
    targetVolts = 0.0;
    io.setVelocity(rps, 0.0);
  }

  /**
   * Returns the latest measured roller speed, in rotations per second.
   *
   * @return measured speed in RPS
   */
  public double getVelocityRps() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the latest commanded open-loop voltage target, in volts.
   *
   * @return commanded voltage target in volts
   */
  public double getTargetVolts() {
    return targetVolts;
  }

  /**
   * Returns the latest commanded closed-loop velocity target, in rotations per second.
   *
   * @return commanded velocity target in RPS
   */
  public double getTargetVelocityRps() {
    return targetVelocityRps;
  }

  /**
   * Returns {@code true} when configured {@link StallDetectionConfig} thresholds have held
   * continuously for the configured debounce duration (always {@code false} if unconfigured).
   *
   * @return {@code true} if stalled / game piece detected
   */
  public boolean isStalled() {
    return stalled;
  }

  /**
   * Returns a command that continuously applies {@code volts} and commands {@code 0 V} on end.
   *
   * @param volts constant voltage output in volts
   * @return voltage command requiring this subsystem
   */
  public Command runVolts(double volts) {
    return runVoltage(volts);
  }

  /**
   * Returns a command that continuously applies {@code voltsSupplier} and commands {@code 0 V} on
   * end.
   *
   * @param voltsSupplier supplier of output voltage in volts
   * @return voltage command requiring this subsystem
   */
  public Command runVolts(DoubleSupplier voltsSupplier) {
    return runVoltage(voltsSupplier);
  }

  /**
   * Returns a command that continuously holds {@code rps} closed-loop velocity and stops on end.
   *
   * @param rps target roller velocity in RPS
   * @return velocity command requiring this subsystem
   */
  public Command runVelocityRps(double rps) {
    return runVelocityRps(() -> rps);
  }

  /**
   * Returns a command that continuously tracks {@code rpsSupplier} and stops on end.
   *
   * @param rpsSupplier supplier of target velocity in RPS
   * @return velocity command requiring this subsystem
   */
  public Command runVelocityRps(DoubleSupplier rpsSupplier) {
    Objects.requireNonNull(rpsSupplier, "rpsSupplier");
    return run(() -> setVelocityRps(rpsSupplier.getAsDouble())).finallyDo(this::stop);
  }

  /**
   * Returns a command that applies {@code activeVolts} whenever {@code condition} is {@code true}
   * and {@code 0.0 V} otherwise, stopping cleanly on end. Ideal for shooter indexers gated on
   * aim/flywheel readiness.
   *
   * @param condition readiness gate predicate
   * @param activeVolts voltage output while {@code condition} holds, in volts
   * @return gated feeding command requiring this subsystem
   */
  public Command runVoltsWhen(BooleanSupplier condition, double activeVolts) {
    return runVoltsWhen(condition, activeVolts, 0.0);
  }

  /**
   * Returns a command that applies {@code activeVolts} when {@code condition} is {@code true} and
   * {@code idleVolts} otherwise, stopping cleanly on end.
   *
   * @param condition readiness gate predicate
   * @param activeVolts voltage output while {@code condition} holds, in volts
   * @param idleVolts voltage output while {@code condition} is {@code false}, in volts
   * @return gated feeding command requiring this subsystem
   */
  public Command runVoltsWhen(BooleanSupplier condition, double activeVolts, double idleVolts) {
    Objects.requireNonNull(condition, "condition");
    return run(() -> setVoltage(condition.getAsBoolean() ? activeVolts : idleVolts))
        .finallyDo(this::stop);
  }

  /**
   * Returns a command that commands {@code activeRps} when {@code condition} holds and {@code
   * idleRps} otherwise, stopping cleanly on end.
   *
   * @param condition readiness gate predicate
   * @param activeRps target speed while {@code condition} holds, in RPS
   * @param idleRps target speed while {@code condition} is {@code false}, in RPS
   * @return gated velocity command requiring this subsystem
   */
  public Command runVelocityWhen(BooleanSupplier condition, double activeRps, double idleRps) {
    Objects.requireNonNull(condition, "condition");
    return run(() -> setVelocityRps(condition.getAsBoolean() ? activeRps : idleRps))
        .finallyDo(this::stop);
  }

  /**
   * Returns a command that runs {@code intakeVolts} until {@link #isStalled()} latches (indicating
   * game-piece capture), then holds {@code holdVolts} until interrupted.
   *
   * @param intakeVolts voltage while intaking, in volts
   * @param holdVolts gentle holding voltage after piece capture, in volts
   * @return intake-and-hold command requiring this subsystem
   */
  public Command intakeUntilStalled(double intakeVolts, double holdVolts) {
    return run(() -> setVoltage(intakeVolts))
        .until(this::isStalled)
        .andThen(run(() -> setVoltage(holdVolts)))
        .finallyDo(this::stop);
  }

  @Override
  protected void onPeriodic(double dtSeconds, double timestampSeconds) {
    StallDetectionConfig stallCfg = config.stallDetectionConfig();
    if (stallCfg == null) {
      stallDwellSeconds = 0.0;
      stalled = false;
      return;
    }
    boolean instantStall =
        MechanismMath.isRollerStalled(
            getVelocityRps(),
            getMaxStatorCurrentAmps(),
            stallCfg.maxVelocityRps(),
            stallCfg.statorCurrentThresholdAmps());
    stallDwellSeconds =
        MechanismMath.updateDwellSeconds(stallDwellSeconds, instantStall, dtSeconds);
    stalled = stallDwellSeconds >= stallCfg.debounceSeconds();
  }

  @Override
  protected void logMechanismTelemetry() {
    String prefix = logPrefix();
    Logging.logDouble(prefix + "/VelocityRps", getVelocityRps(), "rps", Logging.Destination.BOTH);
    Logging.logDouble(prefix + "/TargetVolts", targetVolts, "V", Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        prefix + "/TargetVelocityRps", targetVelocityRps, "rps", Logging.Destination.LOG_ONLY);
    if (config.stallDetectionConfig() != null) {
      Logging.logBoolean(prefix + "/Stalled", stalled, Logging.Destination.BOTH);
    }
  }
}
