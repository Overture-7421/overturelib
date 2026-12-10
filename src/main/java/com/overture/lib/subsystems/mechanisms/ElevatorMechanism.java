// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.subsystems.swerve.CoastRequest;
import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;

/**
 * Ready-to-use linear mechanism subsystem for vertical FRC elevators, climbers, and telescoping
 * slides.
 *
 * <p>Give it your CAD measurements ({@code gearRatio}, {@code drumRadiusMeters}, and optional
 * cascade {@code stageMultiplier}) and it handles all unit conversions so you command heights
 * directly in <strong>meters</strong>. Automatically enables {@code Elevator_Static} gravity
 * compensation (a steady upward voltage that cancels the carriage's weight), enforces safe travel
 * soft limits, supports optional hard-stop homing and gentle slow moves, reports {@link
 * #getExtensionFraction()} so {@code SwerveChassis} can prevent tipping when raised, and wires up
 * {@link com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId.
 */
public class ElevatorMechanism extends BaseMechanism {
  /** Read-only configuration bundle for {@link ElevatorMechanism}, built via {@link #builder}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double minHeightMeters;
    private final double maxHeightMeters;
    private final double startingHeightMeters;
    private final double toleranceMeters;
    private final HomingConfig homingConfig;

    /** Creates an immutable {@link ElevatorMechanism} configuration. */
    private Config(
        MechanismMotorConfig motorConfig,
        double minHeightMeters,
        double maxHeightMeters,
        double startingHeightMeters,
        double toleranceMeters,
        HomingConfig homingConfig) {
      this.motorConfig = motorConfig;
      this.minHeightMeters = minHeightMeters;
      this.maxHeightMeters = maxHeightMeters;
      this.startingHeightMeters = startingHeightMeters;
      this.toleranceMeters = toleranceMeters;
      this.homingConfig = homingConfig;
    }

    /**
     * Starts a fluent builder for configuring an {@link ElevatorMechanism}.
     *
     * @param name unique display name (for example {@code "Elevator"}, used for telemetry logs,
     *     alerts, and {@link com.overture.lib.energy.EnergyBudget})
     * @param leaderCanId CAN bus ID of the main (leader) TalonFX motor
     * @param canBus CAN bus where the elevator motors are wired
     * @return new fluent {@link Builder}
     */
    public static Builder builder(String name, int leaderCanId, CANBus canBus) {
      return new Builder(name, leaderCanId, canBus);
    }

    /**
     * Returns the resolved shared motor, current-limit, PID, and Motion Magic configuration.
     *
     * @return shared motor configuration
     */
    public MechanismMotorConfig motorConfig() {
      return motorConfig;
    }

    /**
     * Returns the lowest allowed carriage height (bottom soft limit), in meters.
     *
     * @return minimum height in meters
     */
    public double minHeightMeters() {
      return minHeightMeters;
    }

    /**
     * Returns the highest allowed carriage height (top soft limit), in meters.
     *
     * @return maximum height in meters
     */
    public double maxHeightMeters() {
      return maxHeightMeters;
    }

    /**
     * Returns the height (in meters) used to initialize the motor sensor at startup, or {@code NaN}
     * if boot position is left untouched (or supplied by an absolute encoder).
     *
     * @return starting height in meters, or {@code NaN}
     */
    public double startingHeightMeters() {
      return startingHeightMeters;
    }

    /**
     * Returns how close (in meters) the carriage must be to its target for {@link
     * ElevatorMechanism#isAtTarget()} to report {@code true}.
     *
     * @return arrival tolerance in meters
     */
    public double toleranceMeters() {
      return toleranceMeters;
    }

    /**
     * Returns the optional hard-stop homing settings, or {@code null} if homing is not configured.
     *
     * @return optional {@link HomingConfig}
     */
    public HomingConfig homingConfig() {
      return homingConfig;
    }

    /**
     * Fluent builder for {@link ElevatorMechanism.Config}. Inherits shared motor, PID, feedforward,
     * Motion Magic, current-limit, and {@link com.overture.lib.energy.EnergyBudget} methods from
     * {@link MechanismBuilder}.
     */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = Double.NaN;
      private double drumRadiusMeters = Double.NaN;
      private double stageMultiplier = 1.0;
      private double explicitRotorRotationsPerMeter = Double.NaN;
      private double minHeightMeters = 0.0;
      private double maxHeightMeters = 1.0;
      private double startingHeightMeters = Double.NaN;
      private double toleranceMeters = 0.02;
      private boolean softLimitsEnabled = true;
      private AbsoluteEncoderConfig absoluteEncoder = null;
      private HomingConfig homingConfig = null;

      /** Starts an elevator builder defaulting to Brake mode so the carriage will not drop. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Brake, CoastRequest.ALWAYS_BRAKE);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the gearbox reduction ratio (how many full turns the motor shaft spins to turn the
       * rope drum or chain sprocket once -- for example, {@code 10.0} for a 10:1 gearbox). Pair
       * with {@link #drumRadiusMeters(double)} or {@link #drumDiameterMeters(double)}.
       *
       * @param gearRatio positive motor-to-drum gear ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the radius of the winding drum or chain sprocket (from shaft center to the center of
       * the rope/chain, called the <em>pitch radius</em>), in meters. Used with {@link
       * #gearRatio(double)} to convert motor rotations directly into meters of carriage travel.
       *
       * @param drumRadiusMeters effective drum/sprocket pitch radius, in meters
       * @return this builder
       */
      public Builder drumRadiusMeters(double drumRadiusMeters) {
        this.drumRadiusMeters = drumRadiusMeters;
        return this;
      }

      /**
       * Sets the drum or sprocket pitch diameter in meters (convenience helper equal to calling
       * {@code drumRadiusMeters(diameter / 2)}).
       *
       * @param drumDiameterMeters effective drum/sprocket pitch diameter, in meters
       * @return this builder
       */
      public Builder drumDiameterMeters(double drumDiameterMeters) {
        return drumRadiusMeters(0.5 * drumDiameterMeters);
      }

      /**
       * Sets the rigging stage multiplier for multi-stage elevators (default {@code 1.0}). Use
       * {@code 1.0} for <em>continuous rigging</em> (the rope runs all the way to the top carriage,
       * so 1 meter of rope pulled equals 1 meter of lift). Use {@code 2.0} for a 2-stage
       * <em>cascade elevator</em> (both stages rise together, so 1 meter of first-stage cable lifts
       * the carriage 2 meters).
       *
       * @param stageMultiplier positive carriage travel per unit drum travel
       * @return this builder
       */
      public Builder stageMultiplier(double stageMultiplier) {
        this.stageMultiplier = stageMultiplier;
        return this;
      }

      /**
       * Directly sets how many motor turns move the elevator by 1 meter (alternative to giving
       * {@link #gearRatio(double)} + {@link #drumRadiusMeters(double)} -- handy for leadscrews or
       * when you measured the conversion with a tape measure).
       *
       * @param rotorRotationsPerMeter positive motor rotor turns per meter of lift
       * @return this builder
       */
      public Builder rotorRotationsPerMeter(double rotorRotationsPerMeter) {
        this.explicitRotorRotationsPerMeter = rotorRotationsPerMeter;
        return this;
      }

      /**
       * Sets the safe physical travel limits {@code [minMeters, maxMeters]}. All commanded heights
       * are clamped inside this range, and TalonFX <em>software limit switches</em> (soft limits)
       * automatically stop the motor at both ends to prevent crashes.
       *
       * @param minMeters bottom travel limit, in meters (usually {@code 0.0})
       * @param maxMeters top travel limit, in meters (must be greater than {@code minMeters})
       * @return this builder
       */
      public Builder rangeMeters(double minMeters, double maxMeters) {
        if (!Double.isFinite(minMeters) || !Double.isFinite(maxMeters) || maxMeters <= minMeters) {
          throw new IllegalArgumentException(
              "Invalid elevator rangeMeters: [" + minMeters + ", " + maxMeters + "]");
        }
        this.minHeightMeters = minMeters;
        this.maxHeightMeters = maxMeters;
        return this;
      }

      /**
       * Tells the elevator what height (in meters) it physically starts at when the robot turns on
       * (for example, {@code 0.0} when stowed at the bottom). Ignored if an absolute CANcoder is
       * attached; if omitted, keeps whatever position the motor already reports.
       *
       * @param heightMeters initial known height in meters
       * @return this builder
       */
      public Builder startingHeightMeters(double heightMeters) {
        this.startingHeightMeters = heightMeters;
        return this;
      }

      /**
       * Sets the arrival <em>tolerance</em> (in meters) -- how close the carriage must get to its
       * setpoint before {@link ElevatorMechanism#isAtTarget()} returns {@code true} and {@link
       * ElevatorMechanism#goToMeters(double)} finishes (default {@code 0.02 m} = 2 cm).
       *
       * @param toleranceMeters non-negative position tolerance in meters
       * @return this builder
       */
      public Builder toleranceMeters(double toleranceMeters) {
        this.toleranceMeters = Math.max(0.0, toleranceMeters);
        return this;
      }

      /**
       * Enables or disables TalonFX <em>software limit switches</em> (soft limits) at {@code
       * [minHeightMeters, maxHeightMeters]} (enabled by default). Soft limits stop the motor inside
       * the controller before it hits the physical ends of travel.
       *
       * @param enabled {@code true} to enforce soft limits in motor firmware
       * @return this builder
       */
      public Builder softLimitsEnabled(boolean enabled) {
        this.softLimitsEnabled = enabled;
        return this;
      }

      /**
       * Attaches an optional single absolute CANcoder to the elevator drum or shaft so it knows its
       * height immediately on power-up.
       *
       * @param absoluteEncoder absolute CANcoder feedback configuration
       * @return this builder
       */
      public Builder absoluteEncoder(AbsoluteEncoderConfig absoluteEncoder) {
        this.absoluteEncoder = absoluteEncoder;
        return this;
      }

      /**
       * Configures <em>hard-stop homing</em> (gently driving into the bottom stop to zero the
       * encoder) for {@link ElevatorMechanism#homeCommand()}.
       *
       * @param homingConfig hard-stop homing voltage, speed/current thresholds, and settle time
       * @return this builder
       */
      public Builder homing(HomingConfig homingConfig) {
        this.homingConfig = homingConfig;
        return this;
      }

      /**
       * Validates all settings and creates the immutable {@link Config}. Automatically turns on
       * {@code Elevator_Static} gravity compensation in Slot0.
       *
       * @return validated elevator configuration
       * @throws IllegalStateException if neither {@code rotorRotationsPerMeter} nor {@code
       *     gearRatio} + {@code drumRadiusMeters} were provided
       */
      public Config build() {
        double rotPerMeter = resolveRotationsPerMeter();
        MechanismMotorConfig motor =
            new MechanismMotorConfig(
                this,
                rotPerMeter,
                GravityTypeValue.Elevator_Static,
                softLimitsEnabled,
                maxHeightMeters,
                softLimitsEnabled,
                minHeightMeters,
                absoluteEncoder);
        return new Config(
            motor,
            minHeightMeters,
            maxHeightMeters,
            startingHeightMeters,
            toleranceMeters,
            homingConfig);
      }

      /** Computes motor turns per meter from either direct input or drum geometry. */
      private double resolveRotationsPerMeter() {
        if (Double.isFinite(explicitRotorRotationsPerMeter)) {
          return explicitRotorRotationsPerMeter;
        }
        if (Double.isFinite(gearRatio) && Double.isFinite(drumRadiusMeters)) {
          return MechanismMath.rotorRotationsPerMeter(gearRatio, drumRadiusMeters, stageMultiplier);
        }
        throw new IllegalStateException(
            "ElevatorMechanism.Config requires either rotorRotationsPerMeter(...) or both"
                + " gearRatio(...) and drumRadiusMeters(...)");
      }
    }
  }

  private final Config config;
  private final MechanismHomingHelper homing;
  private double targetMeters;
  private double manualOffsetMeters = 0.0;

  /**
   * Creates an {@code ElevatorMechanism} wired to real Phoenix 6 motors and sensors. Call directly
   * in {@code RobotContainer}, or call {@code super(config)} from your robot's {@code Elevator}
   * subclass.
   *
   * @param config elevator configuration built via {@link Config#builder}
   */
  public ElevatorMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Internal test constructor injecting fake IO, clock, and robot-enabled supplier. */
  ElevatorMechanism(
      Config config, MechanismIO io, DoubleSupplier clockSeconds, BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
    this.homing = new MechanismHomingHelper(config.homingConfig());
    if (Double.isFinite(config.startingHeightMeters())
        && config.motorConfig().absoluteEncoder() == null) {
      double seed =
          MechanismMath.clamp(
              config.startingHeightMeters(), config.minHeightMeters(), config.maxHeightMeters());
      io.setSensorPosition(seed);
      io.updateInputs(inputs);
      this.targetMeters = seed;
    } else {
      this.targetMeters =
          MechanismMath.clamp(
              inputs.positionMechanismUnits, config.minHeightMeters(), config.maxHeightMeters());
    }
  }

  /**
   * Commands the elevator to move smoothly to {@code meters} using <em>Motion Magic</em> speed
   * profiling (clamped inside the configured travel limits and shifted by any live trim offset).
   *
   * @param meters desired carriage height in meters
   */
  public void setTargetMeters(double meters) {
    setTargetMeters(meters, 0.0);
  }

  /**
   * Commands the elevator to {@code meters} using Motion Magic while adding an extra <em>arbitrary
   * feedforward</em> voltage (for example, extra lift voltage when carrying a heavy game piece or
   * climbing).
   *
   * @param meters desired carriage height in meters (clamped to configured range)
   * @param arbitraryFeedForwardVolts extra voltage added on top of PID and normal feedforward
   */
  public void setTargetMeters(double meters, double arbitraryFeedForwardVolts) {
    targetMeters =
        MechanismMath.clamp(
            meters + manualOffsetMeters, config.minHeightMeters(), config.maxHeightMeters());
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    io.setMotionMagicPosition(targetMeters, arbitraryFeedForwardVolts);
  }

  /**
   * Moves the elevator to {@code meters} at a temporarily slower speed and gentler acceleration
   * using Phoenix 6 <em>Dynamic Motion Magic</em> (for example, lowering gently onto a scoring peg
   * or climbing slowly) without sending blocking CAN config writes.
   *
   * @param meters desired carriage height in meters
   * @param velocityScale fraction/multiplier of configured cruise speed (e.g. {@code 0.4} = 40%
   *     speed)
   * @param accelerationScale fraction/multiplier of configured acceleration (e.g. {@code 0.4})
   */
  public void setTargetMetersSlow(double meters, double velocityScale, double accelerationScale) {
    targetMeters =
        MechanismMath.clamp(
            meters + manualOffsetMeters, config.minHeightMeters(), config.maxHeightMeters());
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    double cruise = Math.max(0.01, motorConfig.motionMagicCruiseVelocity() * velocityScale);
    double accel = Math.max(0.01, motorConfig.motionMagicAcceleration() * accelerationScale);
    io.setDynamicMotionMagicPosition(
        targetMeters, cruise, accel, motorConfig.motionMagicJerk(), 0.0);
  }

  /**
   * Returns the elevator carriage's current measured height, in meters.
   *
   * @return measured height in meters
   */
  public double getHeightMeters() {
    return inputs.positionMechanismUnits;
  }

  /**
   * Returns how fast the elevator carriage is currently moving (positive = going up, negative =
   * going down), in meters per second.
   *
   * @return measured vertical speed in m/s
   */
  public double getVelocityMetersPerSec() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the height setpoint the elevator is currently trying to reach, in meters.
   *
   * @return active target height in meters
   */
  public double getTargetMeters() {
    return targetMeters;
  }

  /**
   * Returns how far the elevator still is from its target ({@code |target - actual|}), in meters.
   *
   * @return absolute height error in meters
   */
  public double getErrorMeters() {
    return Math.abs(targetMeters - getHeightMeters());
  }

  /**
   * Returns how raised the elevator is as a 0-to-1 fraction ({@code 0.0} = fully down, {@code 1.0}
   * = fully raised). Plug {@code elevator::getExtensionFraction} or {@code
   * elevator::getHeightMeters} into {@code SwerveChassisConfig.Builder.centerOfMass(...)} so the
   * drivetrain automatically softens acceleration when the elevator is tall and avoids tipping.
   *
   * @return normalized extension fraction in {@code [0.0, 1.0]}
   */
  public double getExtensionFraction() {
    return MechanismMath.normalizedFraction(
        getHeightMeters(), config.minHeightMeters(), config.maxHeightMeters());
  }

  /**
   * Returns {@code true} when the elevator is homed and within its configured arrival tolerance of
   * the current target height.
   *
   * @return {@code true} when settled at the target height
   */
  public boolean isAtTarget() {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getHeightMeters(), targetMeters, config.toleranceMeters());
  }

  /**
   * Returns {@code true} when the elevator is homed and within tolerance of {@code heightMeters}
   * (useful for triggering a wrist or intake only once the elevator has cleared a specific height).
   *
   * @param heightMeters height to check against, in meters
   * @return {@code true} when within tolerance of {@code heightMeters}
   */
  public boolean isAtHeight(double heightMeters) {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getHeightMeters(), heightMeters, config.toleranceMeters());
  }

  /**
   * Returns {@code true} if the elevator's zero position is trusted (always {@code true} unless
   * {@link HomingConfig} requires homing before moving).
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Manually tells the elevator "you are currently at {@code meters}" and marks it homed (useful
   * for pit zeroing buttons or limit-switch resets).
   *
   * @param meters known physical height right now, in meters
   */
  public void resetPositionMeters(double meters) {
    double clamped =
        MechanismMath.clamp(meters, config.minHeightMeters(), config.maxHeightMeters());
    io.setSensorPosition(clamped);
    inputs.positionMechanismUnits = clamped;
    targetMeters = clamped;
    homing.markHomed();
  }

  /**
   * Shifts all future height targets up or down by {@code deltaMeters} (live <em>trim offset</em>
   * so an operator can nudge scoring heights up/down by 1-2 cm during a match without redeploying
   * code).
   *
   * @param deltaMeters amount to add to the trim offset, in meters
   */
  public void addOffsetMeters(double deltaMeters) {
    if (Double.isFinite(deltaMeters)) {
      manualOffsetMeters += deltaMeters;
    }
  }

  /** Resets any live operator trim offset back to {@code 0.0} meters. */
  public void clearOffset() {
    manualOffsetMeters = 0.0;
  }

  /**
   * Returns the total live operator trim offset currently active, in meters.
   *
   * @return active trim offset in meters
   */
  public double getOffsetMeters() {
    return manualOffsetMeters;
  }

  /**
   * Returns a command that moves the elevator to {@code meters} and keeps holding it there until
   * another command interrupts it (ideal for button holds and default stow commands).
   *
   * @param meters target height in meters
   * @return continuous hold command requiring this subsystem
   */
  public Command holdMeters(double meters) {
    return run(() -> setTargetMeters(meters));
  }

  /**
   * Returns a command that continuously tracks a changing height from {@code metersSupplier} until
   * interrupted.
   *
   * @param metersSupplier supplier returning desired height in meters every 20 ms tick
   * @return continuous tracking command requiring this subsystem
   */
  public Command holdMeters(DoubleSupplier metersSupplier) {
    Objects.requireNonNull(metersSupplier, "metersSupplier");
    return run(() -> setTargetMeters(metersSupplier.getAsDouble()));
  }

  /**
   * Returns a command that moves the elevator to {@code meters} and automatically finishes once
   * {@link #isAtTarget()} becomes {@code true} (ideal for autonomous {@code Commands.sequence}
   * steps).
   *
   * @param meters target height in meters
   * @return go-to command that finishes on arrival
   */
  public Command goToMeters(double meters) {
    return holdMeters(meters).until(this::isAtTarget);
  }

  /**
   * Returns a command that runs <em>hard-stop homing</em>: gently pushes the elevator into its
   * physical stop (temporarily ignoring soft limits), waits until contact settles, stops the motor,
   * resets height to {@code homedPositionUnits}, and marks the elevator homed.
   *
   * @return hard-stop homing command
   * @throws IllegalStateException if {@link Config.Builder#homing(HomingConfig)} was not called
   */
  public Command homeCommand() {
    return homing.createHomeCommand(
        this, io::setVoltageIgnoringSoftLimits, this::resetPositionMeters);
  }

  @Override
  protected boolean isLinearSysId() {
    return true;
  }

  @Override
  protected void onPeriodic(double dtSeconds, double timestampSeconds) {
    homing.update(getVelocityMetersPerSec(), getMaxStatorCurrentAmps(), dtSeconds);
  }

  @Override
  protected void logMechanismTelemetry() {
    String prefix = logPrefix();
    Logging.logDouble(prefix + "/HeightM", getHeightMeters(), "m", Logging.Destination.BOTH);
    Logging.logDouble(prefix + "/TargetM", targetMeters, "m", Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        prefix + "/VelocityMps", getVelocityMetersPerSec(), "m/s", Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/AtTarget", isAtTarget(), Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/Homed", isHomed(), Logging.Destination.LOG_ONLY);
  }
}
