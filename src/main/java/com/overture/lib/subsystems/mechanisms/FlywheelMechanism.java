// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.math.InterpolatingTable;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Ready-to-use high-inertia <em>flywheel</em> subsystem for 1- to N-motor FRC shooters and
 * launchers.
 *
 * <p>A flywheel is a heavy spinning wheel that launches game pieces by transferring its rotational
 * speed. This class defaults to <em>Coast</em> neutral mode and sends {@code 0 V} whenever
 * commanded to {@code 0 RPS} so the motor never violently slams on the brakes and strips belts or
 * gears. Supports direct {@code VelocityVoltage} or acceleration-ramped {@code
 * MotionMagicVelocityVoltage}, optional wheel rim <em>surface speed</em> (m/s), live match speed
 * trim, direct {@link ShotSolution} tracking, and automatic {@link
 * com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId wiring.
 */
public class FlywheelMechanism extends BaseMechanism {
  /** Read-only configuration bundle for {@link FlywheelMechanism}, built via {@link #builder}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double wheelRadiusMeters;
    private final double idleVelocityRps;
    private final double toleranceRps;
    private final boolean useMotionMagicVelocity;

    /** Creates an immutable {@link FlywheelMechanism} configuration. */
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
     * Starts a fluent builder for configuring a {@link FlywheelMechanism}.
     *
     * @param name unique display name (for example {@code "Shooter"}, used for telemetry logs,
     *     alerts, and {@link com.overture.lib.energy.EnergyBudget})
     * @param leaderCanId CAN bus ID of the main (leader) TalonFX motor
     * @param canBus CAN bus where the flywheel motors are wired
     * @return new fluent {@link Builder}
     */
    public static Builder builder(String name, int leaderCanId, CANBus canBus) {
      return new Builder(name, leaderCanId, canBus);
    }

    /**
     * Returns the resolved shared motor, current-limit, PID, and feedforward configuration.
     *
     * @return shared motor configuration
     */
    public MechanismMotorConfig motorConfig() {
      return motorConfig;
    }

    /**
     * Returns the configured flywheel outer radius in meters ({@code 0.0} if not set).
     *
     * @return wheel radius in meters
     */
    public double wheelRadiusMeters() {
      return wheelRadiusMeters;
    }

    /**
     * Returns the warm standby speed held by {@link FlywheelMechanism#idle()} between shots, in
     * rotations per second ({@code 0.0} coasts freely).
     *
     * @return idle velocity in RPS
     */
    public double idleVelocityRps() {
      return idleVelocityRps;
    }

    /**
     * Returns how close (in RPS) the wheel speed must be to the setpoint for {@link
     * FlywheelMechanism#isAtTarget()} to report {@code true}.
     *
     * @return velocity tolerance in RPS
     */
    public double toleranceRps() {
      return toleranceRps;
    }

    /**
     * Returns {@code true} if the flywheel ramps smoothly using {@code MotionMagicVelocityVoltage}
     * instead of jumping directly with {@code VelocityVoltage}.
     *
     * @return {@code true} when Motion Magic velocity ramping is enabled
     */
    public boolean useMotionMagicVelocity() {
      return useMotionMagicVelocity;
    }

    /**
     * Fluent builder for {@link FlywheelMechanism.Config}. Inherits shared follower, PID,
     * feedforward, current-limit, and {@link com.overture.lib.energy.EnergyBudget} methods from
     * {@link MechanismBuilder}.
     */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private double wheelRadiusMeters = 0.0;
      private double idleVelocityRps = 0.0;
      private double toleranceRps = 2.0;
      private boolean useMotionMagicVelocity = false;

      /** Starts a flywheel builder defaulting to Coast mode to protect belts and gearboxes. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralMode.COAST, CoastRequest.ALWAYS_COAST);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the gear or pulley ratio from motor shaft to flywheel shaft (motor turns per 1
       * flywheel turn; values {@code < 1.0} mean geared up for higher speed, values {@code > 1.0}
       * mean geared down for more torque).
       *
       * @param gearRatio positive motor-to-flywheel ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the outer radius of the shooter wheel (in meters) so you can read and command wheel
       * rim <em>surface speed</em> in meters per second.
       *
       * @param wheelRadiusMeters positive wheel radius in meters (for example, {@code 0.0508} for a
       *     4-inch diameter wheel)
       * @return this builder
       */
      public Builder wheelRadiusMeters(double wheelRadiusMeters) {
        this.wheelRadiusMeters = Math.max(0.0, wheelRadiusMeters);
        return this;
      }

      /**
       * Sets the outer diameter of the shooter wheel in meters (convenience helper equal to {@code
       * wheelRadiusMeters(diameter / 2)}).
       *
       * @param wheelDiameterMeters positive wheel diameter in meters
       * @return this builder
       */
      public Builder wheelDiameterMeters(double wheelDiameterMeters) {
        return wheelRadiusMeters(0.5 * wheelDiameterMeters);
      }

      /**
       * Sets a gentle standby spin speed (in rotations per second) held by {@link
       * FlywheelMechanism#idle()} between shots so the wheel spins up to full shooting speed faster
       * without drawing heavy idle power (pass {@code 0.0} to coast to a stop when idle).
       *
       * @param idleVelocityRps warm standby speed in RPS
       * @return this builder
       */
      public Builder idleVelocityRps(double idleVelocityRps) {
        this.idleVelocityRps = idleVelocityRps;
        return this;
      }

      /**
       * Sets the speed <em>tolerance</em> (in RPS) -- how close the measured spin speed must be to
       * the target before {@link FlywheelMechanism#isAtTarget()} and {@link
       * FlywheelMechanism#isAtSpeedFor} return {@code true} so the indexer knows it is safe to
       * fire.
       *
       * @param toleranceRps non-negative speed tolerance in RPS
       * @return this builder
       */
      public Builder toleranceRps(double toleranceRps) {
        this.toleranceRps = Math.max(0.0, toleranceRps);
        return this;
      }

      /**
       * Switches velocity control to Phoenix 6 <em>Motion Magic Velocity</em>, which smoothly ramps
       * speed up and down at the acceleration configured via {@link #motionMagic(double, double)}
       * instead of commanding an instant jump (reduces battery current spikes and belt slip).
       *
       * @param enabled {@code true} to use acceleration-ramped velocity control
       * @return this builder
       */
      public Builder useMotionMagicVelocity(boolean enabled) {
        this.useMotionMagicVelocity = enabled;
        return this;
      }

      /**
       * Validates all settings and creates the immutable {@link Config}.
       *
       * @return validated flywheel configuration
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
        return new Config(
            motor, wheelRadiusMeters, idleVelocityRps, toleranceRps, useMotionMagicVelocity);
      }
    }
  }

  private final Config config;
  private double targetRps;
  private double manualOffsetRps = 0.0;

  /**
   * Creates a {@code FlywheelMechanism} wired to real Phoenix 6 motors.
   *
   * @param config flywheel configuration built via {@link Config#builder}
   */
  public FlywheelMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Internal test constructor injecting fake IO, clock, and robot-enabled supplier. */
  FlywheelMechanism(
      Config config, MechanismIO io, DoubleSupplier clockSeconds, BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
    this.targetRps = config.idleVelocityRps();
  }

  /**
   * Commands the flywheel to spin at {@code rps} rotations per second (shifted by any live trim
   * offset). If {@code rps} is {@code 0.0}, sends {@code 0 V} so the wheel coasts down safely
   * instead of slamming on closed-loop brakes.
   *
   * @param rps desired flywheel speed in rotations per second
   */
  public void setTargetVelocityRps(double rps) {
    setTargetVelocityRps(rps, 0.0);
  }

  /**
   * Commands the flywheel to {@code rps} rotations per second with an extra <em>arbitrary
   * feedforward</em> voltage (coasts at {@code 0 V} when the effective target is zero).
   *
   * @param rps desired flywheel speed in rotations per second
   * @param arbitraryFeedForwardVolts extra voltage added on top of PID and normal velocity FF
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
   * Commands the flywheel speed in revolutions per minute (RPM = 60 x RPS).
   *
   * @param rpm desired flywheel speed in RPM
   */
  public void setTargetVelocityRpm(double rpm) {
    setTargetVelocityRps(MechanismMath.rpmToRps(rpm));
  }

  /**
   * Commands the flywheel to reach an outer-rim <em>surface speed</em> of {@code surfaceSpeedMps}
   * meters per second (requires configuring {@link Config.Builder#wheelRadiusMeters(double)}).
   *
   * @param surfaceSpeedMps desired wheel rim speed in meters per second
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
   * Returns the flywheel's current measured spin speed, in rotations per second (RPS).
   *
   * @return measured velocity in RPS
   */
  public double getVelocityRps() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the flywheel's current measured spin speed, in revolutions per minute (RPM).
   *
   * @return measured velocity in RPM
   */
  public double getVelocityRpm() {
    return MechanismMath.rpsToRpm(getVelocityRps());
  }

  /**
   * Returns the outer-rim <em>surface speed</em> of the shooter wheel in meters per second (returns
   * {@code 0.0} if no wheel radius was configured).
   *
   * @return measured rim surface speed in m/s
   */
  public double getSurfaceSpeedMps() {
    return MechanismMath.rpsToSurfaceSpeedMps(getVelocityRps(), config.wheelRadiusMeters());
  }

  /**
   * Returns the spin speed setpoint the flywheel is currently targeting, in rotations per second.
   *
   * @return active target speed in RPS
   */
  public double getTargetRps() {
    return targetRps;
  }

  /**
   * Returns how far the wheel speed currently is from its target ({@code |target - actual|}), in
   * RPS.
   *
   * @return absolute speed error in RPS
   */
  public double getErrorRps() {
    return Math.abs(targetRps - getVelocityRps());
  }

  /**
   * Returns {@code true} when the measured flywheel speed is within configured tolerance of the
   * current target speed (ready to feed a game piece).
   *
   * @return {@code true} when spun up to target speed
   */
  public boolean isAtTarget() {
    return MechanismMath.isWithinTolerance(getVelocityRps(), targetRps, config.toleranceRps());
  }

  /**
   * Returns {@code true} when the measured flywheel speed is within tolerance of {@code rps}.
   *
   * @param rps speed to compare against, in RPS
   * @return {@code true} when within tolerance of {@code rps}
   */
  public boolean isAtVelocityRps(double rps) {
    return MechanismMath.isWithinTolerance(getVelocityRps(), rps, config.toleranceRps());
  }

  /**
   * Returns {@code true} when {@code solution} is valid and the flywheel is spun up within
   * tolerance of the speed looked up from {@code distanceToRpsTable} for the shot's motion-adjusted
   * virtual distance. Use this inside your shooter readiness check before feeding the indexer.
   *
   * @param solution current shoot-on-the-move {@link ShotSolution} (may be {@code null})
   * @param distanceToRpsTable lookup table mapping shot distance (meters) to flywheel speed (RPS)
   * @return {@code true} when flywheel speed matches the active shot solution
   */
  public boolean isAtSpeedFor(ShotSolution solution, InterpolatingTable distanceToRpsTable) {
    Objects.requireNonNull(distanceToRpsTable, "distanceToRpsTable");
    if (solution == null || !solution.valid()) {
      return false;
    }
    return isAtVelocityRps(distanceToRpsTable.get(solution.virtualDistanceMeters()));
  }

  /**
   * Nudges all future non-zero speed targets up or down by {@code deltaRps} (live <em>trim
   * offset</em> so an operator can compensate for worn balls or battery droop mid-match). Does not
   * stop {@code 0 RPS} from coasting to a stop.
   *
   * @param deltaRps incremental speed adjustment in RPS
   */
  public void addOffsetRps(double deltaRps) {
    if (Double.isFinite(deltaRps)) {
      manualOffsetRps += deltaRps;
    }
  }

  /** Resets any live operator speed trim offset back to {@code 0.0} RPS. */
  public void clearOffset() {
    manualOffsetRps = 0.0;
  }

  /**
   * Returns the current live operator speed trim offset, in RPS.
   *
   * @return active speed trim offset in RPS
   */
  public double getOffsetRps() {
    return manualOffsetRps;
  }

  /**
   * Returns a command that spins the flywheel at {@code rps} rotations per second continuously
   * until interrupted.
   *
   * @param rps target speed in RPS
   * @return continuous velocity-hold command requiring this subsystem
   */
  public Command holdVelocityRps(double rps) {
    return run(() -> setTargetVelocityRps(rps));
  }

  /**
   * Returns a command that spins the flywheel at {@code rpm} revolutions per minute continuously
   * until interrupted.
   *
   * @param rpm target speed in RPM
   * @return continuous velocity-hold command requiring this subsystem
   */
  public Command holdVelocityRpm(double rpm) {
    return holdVelocityRps(MechanismMath.rpmToRps(rpm));
  }

  /**
   * Returns a command that spins the flywheel up to {@code rps} and automatically finishes once
   * {@link #isAtTarget()} becomes {@code true} (handy before starting a feed command in
   * autonomous).
   *
   * @param rps target speed in RPS
   * @return spin-up command that finishes once at speed
   */
  public Command spinUpToRps(double rps) {
    return holdVelocityRps(rps).until(this::isAtTarget);
  }

  /**
   * Returns a command that continuously adjusts flywheel speed from {@code rpsSupplier} every 20 ms
   * tick.
   *
   * @param rpsSupplier supplier returning desired speed in RPS
   * @return continuous velocity-tracking command requiring this subsystem
   */
  public Command trackVelocityRps(DoubleSupplier rpsSupplier) {
    Objects.requireNonNull(rpsSupplier, "rpsSupplier");
    return run(() -> setTargetVelocityRps(rpsSupplier.getAsDouble()));
  }

  /**
   * Returns a command that continuously reads the robot's live shoot-on-the-move {@link
   * ShotSolution}, looks up the matching speed for {@code virtualDistanceMeters} in {@code
   * distanceToRpsTable}, and holds the flywheel at that exact speed (holding the previous valid
   * speed if the solution briefly becomes invalid).
   *
   * @param solutionSupplier supplier providing the latest {@link ShotSolution}
   * @param distanceToRpsTable lookup table mapping shot distance (meters) to flywheel speed (RPS)
   * @return continuous shot-tracking command requiring this subsystem
   */
  public Command trackShotSolution(
      Supplier<ShotSolution> solutionSupplier, InterpolatingTable distanceToRpsTable) {
    Objects.requireNonNull(solutionSupplier, "solutionSupplier");
    Objects.requireNonNull(distanceToRpsTable, "distanceToRpsTable");
    return run(
        () -> {
          ShotSolution sol = solutionSupplier.get();
          double desired =
              (sol != null && sol.valid())
                  ? distanceToRpsTable.get(sol.virtualDistanceMeters())
                  : Math.max(0.0, targetRps - manualOffsetRps);
          setTargetVelocityRps(desired);
        });
  }

  /**
   * Returns a command that holds the configured warm standby speed ({@code idleVelocityRps}), or
   * coasts freely at {@code 0 V} if {@code idleVelocityRps == 0}. Great as a default command.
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
