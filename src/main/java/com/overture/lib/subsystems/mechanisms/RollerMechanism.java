// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Ready-to-use spinning roller subsystem for intake bars, indexers, hopper feeders, kickers,
 * conveyors, and end-effector grabbers.
 *
 * <p>Supports both simple <em>open-loop voltage</em> control (pushing raw volts like {@code 9 V}
 * for intake or {@code -8 V} for eject) and <em>closed-loop velocity</em> control (holding an exact
 * speed in RPS even when grabbing game pieces), conditional feeding ({@link
 * #runVoltsWhen(BooleanSupplier, double)} so an indexer fires only when aim and flywheel are
 * ready), optional current/velocity <em>stall detection</em> ({@link StallDetectionConfig}) to
 * sense when a game piece has been grabbed, and automatic {@link
 * com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId wiring.
 */
public class RollerMechanism extends BaseMechanism {
  /** Read-only configuration bundle for {@link RollerMechanism}, built via {@link #builder}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final StallDetectionConfig stallDetectionConfig;

    /** Creates an immutable {@link RollerMechanism} configuration. */
    private Config(MechanismMotorConfig motorConfig, StallDetectionConfig stallDetectionConfig) {
      this.motorConfig = motorConfig;
      this.stallDetectionConfig = stallDetectionConfig;
    }

    /**
     * Starts a fluent builder for configuring a {@link RollerMechanism}.
     *
     * @param name unique display name (for example {@code "IntakeRoller"} or {@code "Indexer"},
     *     used for telemetry logs, alerts, and {@link com.overture.lib.energy.EnergyBudget})
     * @param leaderCanId CAN bus ID of the main (leader) TalonFX motor
     * @param canBus CAN bus where the roller motors are wired
     * @return new fluent {@link Builder}
     */
    public static Builder builder(String name, int leaderCanId, CANBus canBus) {
      return new Builder(name, leaderCanId, canBus);
    }

    /**
     * Returns the resolved shared motor, current-limit, and optional velocity PID configuration.
     *
     * @return shared motor configuration
     */
    public MechanismMotorConfig motorConfig() {
      return motorConfig;
    }

    /**
     * Returns the optional game-piece / jam stall detection configuration, or {@code null} if
     * disabled.
     *
     * @return optional {@link StallDetectionConfig}
     */
    public StallDetectionConfig stallDetectionConfig() {
      return stallDetectionConfig;
    }

    /**
     * Fluent builder for {@link RollerMechanism.Config}. Inherits shared follower, neutral-mode,
     * PID/feedforward, current-limit, and {@link com.overture.lib.energy.EnergyBudget} methods from
     * {@link MechanismBuilder}.
     */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private StallDetectionConfig stallDetection = null;

      /** Starts a roller builder defaulting to Coast mode (switch to Brake for indexers). */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralMode.COAST, CoastRequest.ALWAYS_COAST);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the gear or pulley ratio from motor shaft to roller shaft (motor turns per 1 roller
       * turn; default {@code 1.0}).
       *
       * @param gearRatio positive motor-to-roller ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Enables debounced <em>stall detection</em> (sensing when the roller slows down while motor
       * stator current spikes) so {@link RollerMechanism#isStalled()} and {@link
       * RollerMechanism#intakeUntilStalled(double, double)} can detect grabbed game pieces without
       * needing a separate beam-break sensor.
       *
       * @param stallDetection stator current, speed, and debounce wait thresholds
       * @return this builder
       */
      public Builder stallDetection(StallDetectionConfig stallDetection) {
        this.stallDetection = stallDetection;
        return this;
      }

      /**
       * Validates all settings and creates the immutable {@link Config}.
       *
       * @return validated roller configuration
       */
      public Config build() {
        MechanismMotorConfig motor =
            new MechanismMotorConfig(
                this,
                gearRatio,
                MechanismMotorConfig.GravityCompensation.NONE,
                false,
                0.0,
                false,
                0.0,
                null);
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
   * Creates a {@code RollerMechanism} wired to real Phoenix 6 motors.
   *
   * @param config roller configuration built via {@link Config#builder}
   */
  public RollerMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Internal test constructor injecting fake IO, clock, and robot-enabled supplier. */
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
   * Commands <em>closed-loop</em> roller spin speed in rotations per second (requires PID/{@code
   * kV} gains in config). Passing {@code 0.0} safely commands {@code 0 V}.
   *
   * @param rps desired roller spin speed in rotations per second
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
   * Returns the roller's current measured spin speed, in rotations per second (RPS).
   *
   * @return measured speed in RPS
   */
  public double getVelocityRps() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the last open-loop voltage target commanded to the roller, in volts.
   *
   * @return active voltage target in volts
   */
  public double getTargetVolts() {
    return targetVolts;
  }

  /**
   * Returns the last closed-loop velocity target commanded to the roller, in rotations per second.
   *
   * @return active velocity target in RPS
   */
  public double getTargetVelocityRps() {
    return targetVelocityRps;
  }

  /**
   * Returns {@code true} once the roller has met {@link StallDetectionConfig} (high stator current
   * and low speed) continuously for the configured debounce wait time -- indicating a grabbed game
   * piece or mechanical jam (always {@code false} if stall detection was not configured).
   *
   * @return {@code true} when stalled / game piece detected
   */
  public boolean isStalled() {
    return stalled;
  }

  /**
   * Returns a command that runs the roller at a constant open-loop voltage while active (for
   * example, while a trigger is held) and automatically stops ({@code 0 V}) when ended.
   *
   * @param volts constant voltage in volts (positive = intake, negative = eject)
   * @return voltage command requiring this subsystem
   */
  public Command runVolts(double volts) {
    return runVoltage(volts);
  }

  /**
   * Returns a command that continuously applies voltage from {@code voltsSupplier} and stops
   * ({@code 0 V}) when ended.
   *
   * @param voltsSupplier supplier returning desired volts each 20 ms tick
   * @return voltage command requiring this subsystem
   */
  public Command runVolts(DoubleSupplier voltsSupplier) {
    return runVoltage(voltsSupplier);
  }

  /**
   * Returns a command that holds a constant closed-loop roller speed in RPS while active and stops
   * ({@code 0 V}) when ended.
   *
   * @param rps target roller speed in rotations per second
   * @return velocity command requiring this subsystem
   */
  public Command runVelocityRps(double rps) {
    return runVelocityRps(() -> rps);
  }

  /**
   * Returns a command that continuously tracks roller speed from {@code rpsSupplier} and stops
   * ({@code 0 V}) when ended.
   *
   * @param rpsSupplier supplier returning desired speed in RPS each 20 ms tick
   * @return velocity command requiring this subsystem
   */
  public Command runVelocityRps(DoubleSupplier rpsSupplier) {
    Objects.requireNonNull(rpsSupplier, "rpsSupplier");
    return run(() -> setVelocityRps(rpsSupplier.getAsDouble())).finallyDo(this::stop);
  }

  /**
   * Returns a gated feeding command that runs at {@code activeVolts} ONLY while {@code condition}
   * is {@code true} (and holds {@code 0.0 V} whenever {@code condition} is {@code false}), stopping
   * cleanly when ended. Ideal for a shooter indexer that should only push balls when both the
   * turret aim and flywheel speed are ready.
   *
   * @param condition readiness check evaluated every 20 ms tick (for example, {@code
   *     this::isShotReady})
   * @param activeVolts voltage output while {@code condition} is {@code true}, in volts
   * @return gated voltage command requiring this subsystem
   */
  public Command runVoltsWhen(BooleanSupplier condition, double activeVolts) {
    return runVoltsWhen(condition, activeVolts, 0.0);
  }

  /**
   * Returns a gated voltage command that applies {@code activeVolts} when {@code condition} is
   * {@code true} and {@code idleVolts} (for example, a gentle hold voltage) when {@code false},
   * stopping cleanly at {@code 0 V} when ended.
   *
   * @param condition condition evaluated every 20 ms tick
   * @param activeVolts voltage output while {@code condition} is {@code true}, in volts
   * @param idleVolts voltage output while {@code condition} is {@code false}, in volts
   * @return gated voltage command requiring this subsystem
   */
  public Command runVoltsWhen(BooleanSupplier condition, double activeVolts, double idleVolts) {
    Objects.requireNonNull(condition, "condition");
    return run(() -> setVoltage(condition.getAsBoolean() ? activeVolts : idleVolts))
        .finallyDo(this::stop);
  }

  /**
   * Returns a gated closed-loop velocity command that spins at {@code activeRps} when {@code
   * condition} is {@code true} and {@code idleRps} when {@code false}, stopping cleanly when ended.
   *
   * @param condition condition evaluated every 20 ms tick
   * @param activeRps target spin speed while {@code condition} is {@code true}, in RPS
   * @param idleRps target spin speed while {@code condition} is {@code false}, in RPS
   * @return gated velocity command requiring this subsystem
   */
  public Command runVelocityWhen(BooleanSupplier condition, double activeRps, double idleRps) {
    Objects.requireNonNull(condition, "condition");
    return run(() -> setVelocityRps(condition.getAsBoolean() ? activeRps : idleRps))
        .finallyDo(this::stop);
  }

  /**
   * Returns an automatic grab-and-hold command: runs the roller at {@code intakeVolts} until
   * debounced {@link #isStalled()} senses a captured game piece, then automatically drops to a
   * gentle {@code holdVolts} (saving power and preventing overheating) until interrupted. Requires
   * {@link Config.Builder#stallDetection(StallDetectionConfig)}.
   *
   * @param intakeVolts strong intake voltage before capture (for example, {@code 9.0 V})
   * @param holdVolts gentle holding voltage after capture (for example, {@code 1.2 V})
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
