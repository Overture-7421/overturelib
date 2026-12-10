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
 * Ready-to-use linear mechanism subsystem for FRC elevators, climbers, and telescoping slides.
 *
 * <p>Converts CAD gear ratio, drum radius, and rigging stage multiplier directly into meters on the
 * TalonFX via {@code SensorToMechanismRatio}, applies {@code Elevator_Static} gravity compensation,
 * enforces soft travel limits, supports optional hard-stop homing and dynamic Motion Magic slow
 * moves, exposes {@link #getExtensionFraction()} for dynamic chassis COM anti-tip tracking, and
 * automatically wires {@link com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId.
 */
public class ElevatorMechanism extends BaseMechanism {
  /** Immutable declarative configuration for {@link ElevatorMechanism}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double minHeightMeters;
    private final double maxHeightMeters;
    private final double startingHeightMeters;
    private final double toleranceMeters;
    private final HomingConfig homingConfig;

    /** Constructs a resolved {@link ElevatorMechanism} configuration. */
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
     * Starts a fluent builder for an {@link ElevatorMechanism}.
     *
     * @param name unique mechanism display name (used for telemetry, alerts, and EnergyBudget)
     * @param leaderCanId CAN ID of the leader TalonFX
     * @param canBus CAN bus hosting the elevator motors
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
     * Returns the reverse soft limit height, in meters.
     *
     * @return minimum height in meters
     */
    public double minHeightMeters() {
      return minHeightMeters;
    }

    /**
     * Returns the forward soft limit height, in meters.
     *
     * @return maximum height in meters
     */
    public double maxHeightMeters() {
      return maxHeightMeters;
    }

    /**
     * Returns the optional startup seed height in meters, or {@code NaN} if not explicitly seeded.
     *
     * @return starting height in meters or {@code NaN}
     */
    public double startingHeightMeters() {
      return startingHeightMeters;
    }

    /**
     * Returns the closed-loop arrival tolerance, in meters.
     *
     * @return position tolerance in meters
     */
    public double toleranceMeters() {
      return toleranceMeters;
    }

    /**
     * Returns the optional hard-stop homing configuration, or {@code null} if not configured.
     *
     * @return optional {@link HomingConfig}
     */
    public HomingConfig homingConfig() {
      return homingConfig;
    }

    /** Fluent builder for {@link ElevatorMechanism.Config}. */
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

      /** Creates a builder defaulting to Brake mode and {@link CoastRequest#ALWAYS_BRAKE}. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Brake, CoastRequest.ALWAYS_BRAKE);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the motor-to-drum gear reduction ratio (motor rotor rotations per drum rotation).
       *
       * @param gearRatio positive gear reduction ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the drum or sprocket pitch radius, in meters.
       *
       * @param drumRadiusMeters effective radius in meters
       * @return this builder
       */
      public Builder drumRadiusMeters(double drumRadiusMeters) {
        this.drumRadiusMeters = drumRadiusMeters;
        return this;
      }

      /**
       * Sets the drum or sprocket pitch diameter, in meters (convenience for {@code diameter / 2}).
       *
       * @param drumDiameterMeters effective diameter in meters
       * @return this builder
       */
      public Builder drumDiameterMeters(double drumDiameterMeters) {
        return drumRadiusMeters(0.5 * drumDiameterMeters);
      }

      /**
       * Sets the cascade rigging stage multiplier ({@code 1.0} for continuous rigging, {@code 2.0}
       * when carriage travels 2x drum cable length).
       *
       * @param stageMultiplier positive rigging stage multiplier
       * @return this builder
       */
      public Builder stageMultiplier(double stageMultiplier) {
        this.stageMultiplier = stageMultiplier;
        return this;
      }

      /**
       * Directly specifies motor rotor rotations per linear meter (useful for leadscrews or
       * empirical calibration instead of {@code gearRatio} + {@code drumRadiusMeters}).
       *
       * @param rotorRotationsPerMeter positive rotor rotations per meter
       * @return this builder
       */
      public Builder rotorRotationsPerMeter(double rotorRotationsPerMeter) {
        this.explicitRotorRotationsPerMeter = rotorRotationsPerMeter;
        return this;
      }

      /**
       * Sets the physical travel bounds {@code [minMeters, maxMeters]} for clamping and TalonFX
       * software limits.
       *
       * @param minMeters lower travel limit in meters
       * @param maxMeters upper travel limit in meters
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
       * Seeds the motor encoder to {@code heightMeters} at startup when no absolute encoder is
       * attached.
       *
       * @param heightMeters initial known height in meters
       * @return this builder
       */
      public Builder startingHeightMeters(double heightMeters) {
        this.startingHeightMeters = heightMeters;
        return this;
      }

      /**
       * Sets the position tolerance for {@link ElevatorMechanism#isAtTarget()}, in meters.
       *
       * @param toleranceMeters positive arrival tolerance in meters
       * @return this builder
       */
      public Builder toleranceMeters(double toleranceMeters) {
        this.toleranceMeters = Math.max(0.0, toleranceMeters);
        return this;
      }

      /**
       * Enables or disables TalonFX hardware-enforced software limit switches at {@code
       * [minHeightMeters, maxHeightMeters]} (enabled by default).
       *
       * @param enabled {@code true} to enable TalonFX soft limits
       * @return this builder
       */
      public Builder softLimitsEnabled(boolean enabled) {
        this.softLimitsEnabled = enabled;
        return this;
      }

      /**
       * Attaches an optional single absolute CANcoder to the elevator drum or shaft.
       *
       * @param absoluteEncoder absolute encoder configuration
       * @return this builder
       */
      public Builder absoluteEncoder(AbsoluteEncoderConfig absoluteEncoder) {
        this.absoluteEncoder = absoluteEncoder;
        return this;
      }

      /**
       * Configures hard-stop velocity/current homing for {@link ElevatorMechanism#homeCommand()}.
       *
       * @param homingConfig hard-stop homing configuration
       * @return this builder
       */
      public Builder homing(HomingConfig homingConfig) {
        this.homingConfig = homingConfig;
        return this;
      }

      /**
       * Resolves and validates the immutable {@link Config}.
       *
       * @return immutable elevator configuration
       * @throws IllegalStateException if neither {@code rotorRotationsPerMeter} nor {@code
       *     gearRatio} + {@code drumRadiusMeters} were supplied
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

      /** Resolves rotor rotations per meter from explicit or drum-geometry parameters. */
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
   * Constructs an {@code ElevatorMechanism} wired to live Phoenix 6 hardware.
   *
   * @param config declarative elevator configuration built via {@link Config#builder}
   */
  public ElevatorMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Package-private constructor injecting IO, clock, and enabled status for unit tests. */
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
   * Commands the elevator to {@code meters} using profiled Motion Magic.
   *
   * @param meters desired carriage height in meters (clamped to configured range)
   */
  public void setTargetMeters(double meters) {
    setTargetMeters(meters, 0.0);
  }

  /**
   * Commands the elevator to {@code meters} with an extra arbitrary voltage feedforward.
   *
   * @param meters desired carriage height in meters (clamped to configured range)
   * @param arbitraryFeedForwardVolts extra feedforward in volts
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
   * Commands the elevator to {@code meters} with dynamically scaled Motion Magic velocity and
   * acceleration (zero CAN config writes).
   *
   * @param meters desired carriage height in meters
   * @param velocityScale positive multiplier applied to configured cruise velocity
   * @param accelerationScale positive multiplier applied to configured acceleration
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
   * Returns the latest measured carriage height, in meters.
   *
   * @return measured height in meters
   */
  public double getHeightMeters() {
    return inputs.positionMechanismUnits;
  }

  /**
   * Returns the latest measured carriage velocity, in meters per second.
   *
   * @return measured velocity in m/s
   */
  public double getVelocityMetersPerSec() {
    return inputs.velocityMechanismUnitsPerSec;
  }

  /**
   * Returns the active clamped height setpoint, in meters.
   *
   * @return target height in meters
   */
  public double getTargetMeters() {
    return targetMeters;
  }

  /**
   * Returns the absolute closed-loop height error {@code |target - actual|}, in meters.
   *
   * @return absolute height error in meters
   */
  public double getErrorMeters() {
    return Math.abs(targetMeters - getHeightMeters());
  }

  /**
   * Returns normalized carriage extension in {@code [0.0, 1.0]} across {@code [minHeightMeters,
   * maxHeightMeters]}. Pass {@code elevator::getExtensionFraction} or {@code
   * elevator::getHeightMeters} directly to {@code SwerveChassisConfig.Builder.centerOfMass(...)}.
   *
   * @return normalized extension fraction in {@code [0.0, 1.0]}
   */
  public double getExtensionFraction() {
    return MechanismMath.normalizedFraction(
        getHeightMeters(), config.minHeightMeters(), config.maxHeightMeters());
  }

  /**
   * Returns {@code true} when homed and within configured tolerance of the active height target.
   *
   * @return {@code true} when settled at target
   */
  public boolean isAtTarget() {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getHeightMeters(), targetMeters, config.toleranceMeters());
  }

  /**
   * Returns {@code true} when homed and within configured tolerance of {@code heightMeters}.
   *
   * @param heightMeters height to compare against, in meters
   * @return {@code true} when within tolerance of {@code heightMeters}
   */
  public boolean isAtHeight(double heightMeters) {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getHeightMeters(), heightMeters, config.toleranceMeters());
  }

  /**
   * Returns whether this elevator has been homed (always {@code true} unless {@link HomingConfig}
   * requires homing).
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Resets the internal sensor position to {@code meters} and marks the elevator homed.
   *
   * @param meters known physical height in meters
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
   * Adds a live match trim offset to subsequent setpoints, in meters.
   *
   * @param deltaMeters incremental trim offset in meters
   */
  public void addOffsetMeters(double deltaMeters) {
    if (Double.isFinite(deltaMeters)) {
      manualOffsetMeters += deltaMeters;
    }
  }

  /** Clears any accumulated live trim offset back to {@code 0.0} meters. */
  public void clearOffset() {
    manualOffsetMeters = 0.0;
  }

  /**
   * Returns the current live trim offset, in meters.
   *
   * @return live offset in meters
   */
  public double getOffsetMeters() {
    return manualOffsetMeters;
  }

  /**
   * Returns a command that continuously holds {@code meters} until interrupted.
   *
   * @param meters target height in meters
   * @return hold command requiring this subsystem
   */
  public Command holdMeters(double meters) {
    return run(() -> setTargetMeters(meters));
  }

  /**
   * Returns a command that continuously tracks {@code metersSupplier} until interrupted.
   *
   * @param metersSupplier supplier of target height in meters
   * @return tracking command requiring this subsystem
   */
  public Command holdMeters(DoubleSupplier metersSupplier) {
    Objects.requireNonNull(metersSupplier, "metersSupplier");
    return run(() -> setTargetMeters(metersSupplier.getAsDouble()));
  }

  /**
   * Returns a command that moves the elevator to {@code meters} and finishes once {@link
   * #isAtTarget()} holds.
   *
   * @param meters target height in meters
   * @return go-to command requiring this subsystem
   */
  public Command goToMeters(double meters) {
    return holdMeters(meters).until(this::isAtTarget);
  }

  /**
   * Returns a command that drives the elevator gently into its hard stop, zeroes position, and
   * marks the elevator homed on clean completion.
   *
   * @return hard-stop homing command
   * @throws IllegalStateException if no {@link HomingConfig} was configured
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
