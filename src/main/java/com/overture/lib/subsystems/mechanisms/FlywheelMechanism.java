// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.math.InterpolatingTable;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.subsystems.swerve.CoastRequest;
import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;

/**
 * Ready-to-use high-inertia velocity flywheel subsystem for 1- to N-motor FRC shooters and
 * launchers.
 *
 * <p>Defaults to Coast neutral mode, coasts cleanly at {@code 0 V} when commanded to zero speed
 * (avoiding destructive active braking), supports standard {@code VelocityVoltage} or ramped {@code
 * MotionMagicVelocityVoltage}, optional wheel surface-speed (m/s) conversions, live match speed
 * trim, direct {@link ShotSolution} tracking, and automatic {@link
 * com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId wiring.
 */
public class FlywheelMechanism extends BaseMechanism {
  /** Immutable declarative configuration for {@link FlywheelMechanism}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double wheelRadiusMeters;
    private final double idleVelocityRps;
    private final double toleranceRps;
    private final boolean useMotionMagicVelocity;

    /** Constructs a resolved {@link FlywheelMechanism} configuration. */
    private Config(
        MechanismMotorConfig motorConfig,
        double wheelRadiusMeters,
        double idleVelocityRps,
        double toleranceRps,
        boolean useMotionMagicVelocity) {
      this.motorConfig = motorConfig;
      this.wheelRadiusMeters = wheelRadiusMeters;
      this.idleVelocityRps = idleVelocityRps;
      this.toleranceRps = toleranceRps;
      this.useMotionMagicVelocity = useMotionMagicVelocity;
    }

    /**
     * Starts a fluent builder for a {@link FlywheelMechanism}.
     *
     * @param name unique mechanism display name (used for telemetry, alerts, and EnergyBudget)
     * @param leaderCanId CAN ID of the leader TalonFX
     * @param canBus CAN bus hosting the flywheel motors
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
     * Returns the configured flywheel wheel radius in meters ({@code 0.0} if unspecified).
     *
     * @return wheel radius in meters
     */
    public double wheelRadiusMeters() {
      return wheelRadiusMeters;
    }

    /**
     * Returns the warm idle speed held by {@link FlywheelMechanism#idle()}, in rotations per
     * second.
     *
     * @return idle velocity in RPS
     */
    public double idleVelocityRps() {
      return idleVelocityRps;
    }

    /**
     * Returns the closed-loop speed readiness tolerance, in rotations per second.
     *
     * @return velocity tolerance in RPS
     */
    public double toleranceRps() {
      return toleranceRps;
    }

    /**
     * Returns {@code true} when using {@code MotionMagicVelocityVoltage} ramping instead of direct
     * {@code VelocityVoltage}.
     *
     * @return {@code true} for Motion Magic velocity ramping
     */
    public boolean useMotionMagicVelocity() {
      return useMotionMagicVelocity;
    }

    /** Fluent builder for {@link FlywheelMechanism.Config}. */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private double wheelRadiusMeters = 0.0;
      private double idleVelocityRps = 0.0;
      private double toleranceRps = 2.0;
      private boolean useMotionMagicVelocity = false;

      /** Creates a builder defaulting to Coast mode and {@link CoastRequest#ALWAYS_COAST}. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Coast, CoastRequest.ALWAYS_COAST);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the motor-to-flywheel gear ratio (motor rotor rotations per flywheel rotation).
       *
       * @param gearRatio positive gear ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the flywheel radius in meters to enable surface-speed (m/s) helpers.
       *
       * @param wheelRadiusMeters positive wheel radius in meters
       * @return this builder
       */
      public Builder wheelRadiusMeters(double wheelRadiusMeters) {
        this.wheelRadiusMeters = Math.max(0.0, wheelRadiusMeters);
        return this;
      }

      /**
       * Sets the flywheel diameter in meters (convenience for {@code diameter / 2}).
       *
       * @param wheelDiameterMeters positive wheel diameter in meters
       * @return this builder
       */
      public Builder wheelDiameterMeters(double wheelDiameterMeters) {
        return wheelRadiusMeters(0.5 * wheelDiameterMeters);
      }

      /**
       * Sets the warm idle speed held by {@link FlywheelMechanism#idle()}, in rotations per second
       * ({@code 0.0} coasts at {@code 0 V}).
       *
       * @param idleVelocityRps idle speed in RPS
       * @return this builder
       */
      public Builder idleVelocityRps(double idleVelocityRps) {
        this.idleVelocityRps = idleVelocityRps;
        return this;
      }

      /**
       * Sets the closed-loop speed tolerance for {@link FlywheelMechanism#isAtTarget()}, in RPS.
       *
       * @param toleranceRps non-negative tolerance in RPS
       * @return this builder
       */
      public Builder toleranceRps(double toleranceRps) {
        this.toleranceRps = Math.max(0.0, toleranceRps);
        return this;
      }

      /**
       * Enables {@code MotionMagicVelocityVoltage} acceleration-ramped velocity control (remember
       * to set {@link #motionMagic(double, double)} acceleration).
       *
       * @param enabled {@code true} to use Motion Magic velocity ramping
       * @return this builder
       */
      public Builder useMotionMagicVelocity(boolean enabled) {
        this.useMotionMagicVelocity = enabled;
        return this;
      }

      /**
       * Resolves and validates the immutable {@link Config}.
       *
       * @return immutable flywheel configuration
       */
      public Config build() {
        MechanismMotorConfig motor =
            new MechanismMotorConfig(this, gearRatio, null, false, 0.0, false, 0.0, null);
        return new Config(
            motor, wheelRadiusMeters, idleVelocityRps, toleranceRps, useMotionMagicVelocity);
      }
    }
  }

  private final Config config;
  private double targetRps;
  private double manualOffsetRps = 0.0;

  /**
   * Constructs a {@code FlywheelMechanism} wired to live Phoenix 6 hardware.
   *
   * @param config declarative flywheel configuration built via {@link Config#builder}
   */
  public FlywheelMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Package-private constructor injecting IO, clock, and enabled state for unit tests. */
  FlywheelMechanism(
      Config config, MechanismIO io, DoubleSupplier clockSeconds, BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
    this.targetRps = config.idleVelocityRps();
  }

  /**
   * Commands the flywheel to {@code rps} rotations per second (coasting cleanly at {@code 0 V} when
   * the effective target is zero).
   *
   * @param rps desired flywheel speed in rotations per second
   */
  public void setTargetVelocityRps(double rps) {
    setTargetVelocityRps(rps, 0.0);
  }

  /**
   * Commands the flywheel to {@code rps} rotations per second with optional arbitrary voltage
   * feedforward (coasting at {@code 0 V} when the effective target is zero).
   *
   * @param rps desired flywheel speed in rotations per second
   * @param arbitraryFeedForwardVolts extra feedforward in volts
   */
  public void setTargetVelocityRps(double rps, double arbitraryFeedForwardVolts) {
    if (!Double.isFinite(rps) || Math.abs(rps) < 1e-6) {
      targetRps = 0.0;
      io.setVoltage(0.0);
      return;
    }
    targetRps = rps + manualOffsetRps;
    if (Math.abs(targetRps) < 1e-6) {
      targetRps = 0.0;
      io.setVoltage(0.0);
      return;
    }
    if (config.useMotionMagicVelocity()) {
      io.setMotionMagicVelocity(targetRps, arbitraryFeedForwardVolts);
    } else {
      io.setVelocity(targetRps, arbitraryFeedForwardVolts);
    }
  }

  /**
   * Commands the flywheel speed in revolutions per minute.
   *
   * @param rpm desired flywheel speed in RPM
   */
  public void setTargetVelocityRpm(double rpm) {
    setTargetVelocityRps(MechanismMath.rpmToRps(rpm));
  }

  /**
   * Commands the flywheel to achieve {@code surfaceSpeedMps} wheel rim speed (requires {@link
   * Config.Builder#wheelRadiusMeters(double)}).
   *
   * @param surfaceSpeedMps desired wheel surface speed in m/s
   */
  public void setTargetSurfaceSpeedMps(double surfaceSpeedMps) {
    setTargetVelocityRps(
        MechanismMath.surfaceSpeedMpsToRps(surfaceSpeedMps, config.wheelRadiusMeters()));
  }

  @Override
  public void stop() {
    targetRps = 0.0;
    super.stop();
  }

  /**
   * Returns the latest measured flywheel speed, in rotations per second.
   *
   * @return measured velocity in RPS
   */
  public double getVelocityRps() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the latest measured flywheel speed, in RPM.
   *
   * @return measured velocity in RPM
   */
  public double getVelocityRpm() {
    return MechanismMath.rpsToRpm(getVelocityRps());
  }

  /**
   * Returns the latest measured wheel surface speed in m/s ({@code 0.0} if no wheel radius was
   * configured).
   *
   * @return surface speed in m/s
   */
  public double getSurfaceSpeedMps() {
    return MechanismMath.rpsToSurfaceSpeedMps(getVelocityRps(), config.wheelRadiusMeters());
  }

  /**
   * Returns the active flywheel speed setpoint, in rotations per second.
   *
   * @return target speed in RPS
   */
  public double getTargetRps() {
    return targetRps;
  }

  /**
   * Returns the absolute closed-loop speed error {@code |target - actual|}, in RPS.
   *
   * @return absolute speed error in RPS
   */
  public double getErrorRps() {
    return Math.abs(targetRps - getVelocityRps());
  }

  /**
   * Returns {@code true} when measured speed is within configured tolerance of the active setpoint.
   *
   * @return {@code true} when at target velocity
   */
  public boolean isAtTarget() {
    return MechanismMath.isWithinTolerance(getVelocityRps(), targetRps, config.toleranceRps());
  }

  /**
   * Returns {@code true} when measured speed is within configured tolerance of {@code rps}.
   *
   * @param rps speed to compare against, in RPS
   * @return {@code true} when within tolerance of {@code rps}
   */
  public boolean isAtVelocityRps(double rps) {
    return MechanismMath.isWithinTolerance(getVelocityRps(), rps, config.toleranceRps());
  }

  /**
   * Returns {@code true} when {@code solution} is valid and flywheel speed is within tolerance of
   * the target speed looked up from {@code distanceToRpsTable}.
   *
   * @param solution active {@link ShotSolution} (nullable)
   * @param distanceToRpsTable lookup table mapping virtual distance (m) to flywheel RPS
   * @return {@code true} when spun up to the solved shot speed
   */
  public boolean isAtSpeedFor(ShotSolution solution, InterpolatingTable distanceToRpsTable) {
    Objects.requireNonNull(distanceToRpsTable, "distanceToRpsTable");
    if (solution == null || !solution.valid()) {
      return false;
    }
    return isAtVelocityRps(distanceToRpsTable.get(solution.virtualDistanceMeters()));
  }

  /**
   * Adds a live match trim offset to non-zero velocity setpoints, in RPS.
   *
   * @param deltaRps incremental speed trim in RPS
   */
  public void addOffsetRps(double deltaRps) {
    if (Double.isFinite(deltaRps)) {
      manualOffsetRps += deltaRps;
    }
  }

  /** Clears any accumulated live velocity trim offset back to {@code 0.0} RPS. */
  public void clearOffset() {
    manualOffsetRps = 0.0;
  }

  /**
   * Returns the current live velocity trim offset, in RPS.
   *
   * @return live offset in RPS
   */
  public double getOffsetRps() {
    return manualOffsetRps;
  }

  /**
   * Returns a command that continuously holds {@code rps} until interrupted.
   *
   * @param rps target speed in RPS
   * @return hold-velocity command requiring this subsystem
   */
  public Command holdVelocityRps(double rps) {
    return run(() -> setTargetVelocityRps(rps));
  }

  /**
   * Returns a command that continuously holds {@code rpm} until interrupted.
   *
   * @param rpm target speed in RPM
   * @return hold-velocity command requiring this subsystem
   */
  public Command holdVelocityRpm(double rpm) {
    return holdVelocityRps(MechanismMath.rpmToRps(rpm));
  }

  /**
   * Returns a command that spins up to {@code rps} and finishes once {@link #isAtTarget()} holds.
   *
   * @param rps target speed in RPS
   * @return spin-up command requiring this subsystem
   */
  public Command spinUpToRps(double rps) {
    return holdVelocityRps(rps).until(this::isAtTarget);
  }

  /**
   * Returns a command that continuously tracks {@code rpsSupplier} until interrupted.
   *
   * @param rpsSupplier supplier of target speed in RPS
   * @return tracking command requiring this subsystem
   */
  public Command trackVelocityRps(DoubleSupplier rpsSupplier) {
    Objects.requireNonNull(rpsSupplier, "rpsSupplier");
    return run(() -> setTargetVelocityRps(rpsSupplier.getAsDouble()));
  }

  /**
   * Returns a command that continuously tracks flywheel RPS from live {@link ShotSolution}
   * distances via {@code distanceToRpsTable}.
   *
   * @param solutionSupplier supplier of the active {@link ShotSolution}
   * @param distanceToRpsTable lookup table mapping virtual distance (m) to flywheel RPS
   * @return shot-tracking command requiring this subsystem
   */
  public Command trackShotSolution(
      Supplier<ShotSolution> solutionSupplier, InterpolatingTable distanceToRpsTable) {
    Objects.requireNonNull(solutionSupplier, "solutionSupplier");
    Objects.requireNonNull(distanceToRpsTable, "distanceToRpsTable");
    return run(() -> {
      ShotSolution sol = solutionSupplier.get();
      double desired =
          (sol != null && sol.valid())
              ? distanceToRpsTable.get(sol.virtualDistanceMeters())
              : Math.max(0.0, targetRps - manualOffsetRps);
      setTargetVelocityRps(desired);
    });
  }

  /**
   * Returns a command that holds the configured warm idle speed (or coasts at {@code 0 V} when
   * {@code idleVelocityRps == 0}).
   *
   * @return idle command requiring this subsystem
   */
  public Command idle() {
    return holdVelocityRps(config.idleVelocityRps());
  }

  @Override
  protected void logMechanismTelemetry() {
    String prefix = logPrefix();
    Logging.logDouble(prefix + "/VelocityRps", getVelocityRps(), "rps", Logging.Destination.BOTH);
    Logging.logDouble(prefix + "/TargetRps", targetRps, "rps", Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/AtTarget", isAtTarget(), Logging.Destination.LOG_ONLY);
  }
}
