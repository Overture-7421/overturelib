// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.GravityTypeValue;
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
import org.wpilib.math.geometry.Rotation2d;

/**
 * Ready-to-use bounded angular mechanism subsystem for single-jointed arms, wrists, intake pivots,
 * and shooter hoods.
 *
 * <p>Supports optional {@code Arm_Cosine} gravity compensation (0 deg = horizontal forward), single
 * absolute CANcoders (fused, remote, or startup-seeded), soft angular limits, hard-stop homing,
 * non-blocking dynamic Motion Magic slow moves, live trim offsets, {@link ShotSolution} hood
 * tracking, and automatic {@link com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId
 * wiring.
 */
public class ArmMechanism extends BaseMechanism {
  /** Immutable declarative configuration for {@link ArmMechanism}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double minAngleDegrees;
    private final double maxAngleDegrees;
    private final double startingAngleDegrees;
    private final double toleranceDegrees;
    private final HomingConfig homingConfig;

    /** Constructs a resolved {@link ArmMechanism} configuration. */
    private Config(
        MechanismMotorConfig motorConfig,
        double minAngleDegrees,
        double maxAngleDegrees,
        double startingAngleDegrees,
        double toleranceDegrees,
        HomingConfig homingConfig) {
      this.motorConfig = motorConfig;
      this.minAngleDegrees = minAngleDegrees;
      this.maxAngleDegrees = maxAngleDegrees;
      this.startingAngleDegrees = startingAngleDegrees;
      this.toleranceDegrees = toleranceDegrees;
      this.homingConfig = homingConfig;
    }

    /**
     * Starts a fluent builder for an {@link ArmMechanism}.
     *
     * @param name unique mechanism display name (used for telemetry, alerts, and EnergyBudget)
     * @param leaderCanId CAN ID of the leader TalonFX
     * @param canBus CAN bus hosting the mechanism's motors and optional CANcoder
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
     * Returns the reverse angular soft limit, in degrees.
     *
     * @return minimum angle in degrees
     */
    public double minAngleDegrees() {
      return minAngleDegrees;
    }

    /**
     * Returns the forward angular soft limit, in degrees.
     *
     * @return maximum angle in degrees
     */
    public double maxAngleDegrees() {
      return maxAngleDegrees;
    }

    /**
     * Returns the optional startup seed angle in degrees, or {@code NaN} if not explicitly seeded.
     *
     * @return starting angle in degrees or {@code NaN}
     */
    public double startingAngleDegrees() {
      return startingAngleDegrees;
    }

    /**
     * Returns the closed-loop arrival tolerance, in degrees.
     *
     * @return angular tolerance in degrees
     */
    public double toleranceDegrees() {
      return toleranceDegrees;
    }

    /**
     * Returns the optional hard-stop homing configuration, or {@code null} if not configured.
     *
     * @return optional {@link HomingConfig}
     */
    public HomingConfig homingConfig() {
      return homingConfig;
    }

    /** Fluent builder for {@link ArmMechanism.Config}. */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private double minAngleDegrees = 0.0;
      private double maxAngleDegrees = 90.0;
      private double startingAngleDegrees = Double.NaN;
      private double toleranceDegrees = 2.0;
      private boolean gravityCompensation = true;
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
       * Sets the motor-to-mechanism gear ratio (motor rotor rotations per mechanism rotation).
       *
       * @param gearRatio positive gear reduction ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the physical angular travel bounds {@code [minDegrees, maxDegrees]} for clamping and
       * TalonFX software limits.
       *
       * @param minDegrees reverse angle limit in degrees
       * @param maxDegrees forward angle limit in degrees
       * @return this builder
       */
      public Builder rangeDegrees(double minDegrees, double maxDegrees) {
        if (!Double.isFinite(minDegrees)
            || !Double.isFinite(maxDegrees)
            || maxDegrees <= minDegrees) {
          throw new IllegalArgumentException(
              "Invalid arm rangeDegrees: [" + minDegrees + ", " + maxDegrees + "]");
        }
        this.minAngleDegrees = minDegrees;
        this.maxAngleDegrees = maxDegrees;
        return this;
      }

      /**
       * Seeds the motor encoder to {@code angleDegrees} at startup when no absolute encoder is
       * attached.
       *
       * @param angleDegrees initial known angle in degrees
       * @return this builder
       */
      public Builder startingAngleDegrees(double angleDegrees) {
        this.startingAngleDegrees = angleDegrees;
        return this;
      }

      /**
       * Sets the angular tolerance for {@link ArmMechanism#isAtTarget()}, in degrees.
       *
       * @param toleranceDegrees non-negative tolerance in degrees
       * @return this builder
       */
      public Builder toleranceDegrees(double toleranceDegrees) {
        this.toleranceDegrees = Math.max(0.0, toleranceDegrees);
        return this;
      }

      /**
       * Toggles Phoenix 6 {@code Arm_Cosine} gravity compensation (enabled by default; disable for
       * gravity-free mechanisms such as lightweight shooter hoods or horizontal pivots).
       *
       * @param enabled {@code true} for {@code Arm_Cosine}, {@code false} for no gravity type
       * @return this builder
       */
      public Builder gravityCompensation(boolean enabled) {
        this.gravityCompensation = enabled;
        return this;
      }

      /**
       * Configures Motion Magic cruise velocity and acceleration in degrees per second (convenience
       * alternative to {@link #motionMagic(double, double)} in rotations per second).
       *
       * @param cruiseDegPerSec cruise speed in degrees per second
       * @param accelDegPerSec2 acceleration in degrees per second squared
       * @return this builder
       */
      public Builder motionMagicDegrees(double cruiseDegPerSec, double accelDegPerSec2) {
        return motionMagic(
            MechanismMath.degreesToRotations(cruiseDegPerSec),
            MechanismMath.degreesToRotations(accelDegPerSec2));
      }

      /**
       * Enables or disables TalonFX software limit switches at {@code [minAngleDegrees,
       * maxAngleDegrees]} (enabled by default).
       *
       * @param enabled {@code true} to enable TalonFX soft limits
       * @return this builder
       */
      public Builder softLimitsEnabled(boolean enabled) {
        this.softLimitsEnabled = enabled;
        return this;
      }

      /**
       * Attaches an optional single absolute CANcoder (fused, remote, or startup-seeded).
       *
       * @param absoluteEncoder absolute encoder configuration
       * @return this builder
       */
      public Builder absoluteEncoder(AbsoluteEncoderConfig absoluteEncoder) {
        this.absoluteEncoder = absoluteEncoder;
        return this;
      }

      /**
       * Configures hard-stop velocity/current homing for {@link ArmMechanism#homeCommand()}.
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
       * @return immutable arm configuration
       */
      public Config build() {
        GravityTypeValue gravity = gravityCompensation ? GravityTypeValue.Arm_Cosine : null;
        MechanismMotorConfig motor =
            new MechanismMotorConfig(
                this,
                gearRatio,
                gravity,
                softLimitsEnabled,
                MechanismMath.degreesToRotations(maxAngleDegrees),
                softLimitsEnabled,
                MechanismMath.degreesToRotations(minAngleDegrees),
                absoluteEncoder);
        return new Config(
            motor,
            minAngleDegrees,
            maxAngleDegrees,
            startingAngleDegrees,
            toleranceDegrees,
            homingConfig);
      }
    }
  }

  private final Config config;
  private final MechanismHomingHelper homing;
  private double targetDegrees;
  private double manualOffsetDegrees = 0.0;

  /**
   * Constructs an {@code ArmMechanism} wired to live Phoenix 6 hardware.
   *
   * @param config declarative arm configuration built via {@link Config#builder}
   */
  public ArmMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Package-private constructor injecting IO, clock, and enabled status for unit tests. */
  ArmMechanism(
      Config config, MechanismIO io, DoubleSupplier clockSeconds, BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
    this.homing = new MechanismHomingHelper(config.homingConfig());
    if (Double.isFinite(config.startingAngleDegrees())
        && config.motorConfig().absoluteEncoder() == null) {
      double seed =
          MechanismMath.clamp(
              config.startingAngleDegrees(), config.minAngleDegrees(), config.maxAngleDegrees());
      io.setSensorPosition(MechanismMath.degreesToRotations(seed));
      io.updateInputs(inputs);
      this.targetDegrees = seed;
    } else {
      this.targetDegrees =
          MechanismMath.clamp(
              getAngleDegrees(), config.minAngleDegrees(), config.maxAngleDegrees());
    }
  }

  /**
   * Commands the arm to {@code degrees} using profiled Motion Magic.
   *
   * @param degrees desired mechanism angle in degrees (clamped to configured range)
   */
  public void setTargetDegrees(double degrees) {
    setTargetDegrees(degrees, 0.0);
  }

  /**
   * Commands the arm to {@code degrees} with an extra arbitrary voltage feedforward.
   *
   * @param degrees desired mechanism angle in degrees (clamped to configured range)
   * @param arbitraryFeedForwardVolts extra feedforward in volts
   */
  public void setTargetDegrees(double degrees, double arbitraryFeedForwardVolts) {
    targetDegrees =
        MechanismMath.clamp(
            degrees + manualOffsetDegrees, config.minAngleDegrees(), config.maxAngleDegrees());
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    io.setMotionMagicPosition(
        MechanismMath.degreesToRotations(targetDegrees), arbitraryFeedForwardVolts);
  }

  /**
   * Commands the arm to {@code degrees} with dynamically scaled Motion Magic cruise speed and
   * acceleration (zero CAN config writes; ideal for gentle game-piece compression).
   *
   * @param degrees desired mechanism angle in degrees
   * @param velocityScale positive multiplier applied to configured cruise velocity
   * @param accelerationScale positive multiplier applied to configured acceleration
   */
  public void setTargetDegreesSlow(double degrees, double velocityScale, double accelerationScale) {
    targetDegrees =
        MechanismMath.clamp(
            degrees + manualOffsetDegrees, config.minAngleDegrees(), config.maxAngleDegrees());
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    double cruise = Math.max(0.01, motorConfig.motionMagicCruiseVelocity() * velocityScale);
    double accel = Math.max(0.01, motorConfig.motionMagicAcceleration() * accelerationScale);
    io.setDynamicMotionMagicPosition(
        MechanismMath.degreesToRotations(targetDegrees),
        cruise,
        accel,
        motorConfig.motionMagicJerk(),
        0.0);
  }

  /**
   * Commands the arm to {@code angle} using profiled Motion Magic.
   *
   * @param angle desired mechanism angle
   */
  public void setTargetAngle(Rotation2d angle) {
    setTargetDegrees(Objects.requireNonNull(angle, "angle").getDegrees());
  }

  /**
   * Returns the latest measured mechanism angle, in degrees.
   *
   * @return measured angle in degrees
   */
  public double getAngleDegrees() {
    return MechanismMath.rotationsToDegrees(inputs.positionMechanismUnits);
  }

  /**
   * Returns the latest measured mechanism angle as a {@link Rotation2d}.
   *
   * @return measured angle
   */
  public Rotation2d getAngle() {
    return Rotation2d.fromDegrees(getAngleDegrees());
  }

  /**
   * Returns the latest measured angular velocity, in degrees per second.
   *
   * @return measured velocity in degrees per second
   */
  public double getVelocityDegreesPerSec() {
    return MechanismMath.rpsToDegreesPerSec(inputs.velocityMechanismUnitsPerSec);
  }

  /**
   * Returns the active clamped angular setpoint, in degrees.
   *
   * @return target angle in degrees
   */
  public double getTargetDegrees() {
    return targetDegrees;
  }

  /**
   * Returns the absolute angular error {@code |target - actual|}, in degrees.
   *
   * @return absolute angular error in degrees
   */
  public double getErrorDegrees() {
    return Math.abs(targetDegrees - getAngleDegrees());
  }

  /**
   * Returns normalized position in {@code [0.0, 1.0]} across {@code [minAngleDegrees,
   * maxAngleDegrees]}.
   *
   * @return normalized fraction in {@code [0.0, 1.0]}
   */
  public double getNormalizedPosition() {
    return MechanismMath.normalizedFraction(
        getAngleDegrees(), config.minAngleDegrees(), config.maxAngleDegrees());
  }

  /**
   * Returns normalized progress in {@code [0.0, 1.0]} from {@code startDegrees} ({@code 0.0}) to
   * {@code endDegrees} ({@code 1.0}), supporting reversed endpoints (for example, {@code stow = 80
   * deg} to {@code deploy = 4 deg}).
   *
   * @param startDegrees angle representing {@code 0.0}
   * @param endDegrees angle representing {@code 1.0}
   * @return normalized fraction in {@code [0.0, 1.0]}
   */
  public double getFractionBetween(double startDegrees, double endDegrees) {
    return MechanismMath.normalizedFraction(getAngleDegrees(), startDegrees, endDegrees);
  }

  /**
   * Returns {@code true} when homed and within configured tolerance of the active angle setpoint.
   *
   * @return {@code true} when settled at target
   */
  public boolean isAtTarget() {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getAngleDegrees(), targetDegrees, config.toleranceDegrees());
  }

  /**
   * Returns {@code true} when homed and within configured tolerance of {@code angleDegrees}.
   *
   * @param angleDegrees angle to compare against, in degrees
   * @return {@code true} when within tolerance of {@code angleDegrees}
   */
  public boolean isAtAngleDegrees(double angleDegrees) {
    double clamped =
        MechanismMath.clamp(angleDegrees, config.minAngleDegrees(), config.maxAngleDegrees());
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(getAngleDegrees(), clamped, config.toleranceDegrees());
  }

  /**
   * Returns {@code true} when {@code solution} is valid and this mechanism (for example, a shooter
   * hood) is within tolerance of the angle looked up from {@code distanceToDegreesTable}.
   *
   * @param solution active {@link ShotSolution} (nullable)
   * @param distanceToDegreesTable lookup table mapping virtual shot distance (m) to angle (deg)
   * @return {@code true} when within tolerance of the solved hood angle
   */
  public boolean isAtAngleFor(ShotSolution solution, InterpolatingTable distanceToDegreesTable) {
    Objects.requireNonNull(distanceToDegreesTable, "distanceToDegreesTable");
    if (solution == null || !solution.valid()) {
      return false;
    }
    return isAtAngleDegrees(distanceToDegreesTable.get(solution.virtualDistanceMeters()));
  }

  /**
   * Returns whether this mechanism has been homed.
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Resets the internal sensor angle to {@code degrees} and marks the mechanism homed.
   *
   * @param degrees known physical angle in degrees
   */
  public void resetPositionDegrees(double degrees) {
    double clamped =
        MechanismMath.clamp(degrees, config.minAngleDegrees(), config.maxAngleDegrees());
    double rotations = MechanismMath.degreesToRotations(clamped);
    io.setSensorPosition(rotations);
    inputs.positionMechanismUnits = rotations;
    targetDegrees = clamped;
    homing.markHomed();
  }

  /**
   * Adds a live match trim offset to subsequent setpoints, in degrees.
   *
   * @param deltaDegrees incremental trim offset in degrees
   */
  public void addOffsetDegrees(double deltaDegrees) {
    if (Double.isFinite(deltaDegrees)) {
      manualOffsetDegrees += deltaDegrees;
    }
  }

  /** Clears any accumulated live trim offset back to {@code 0.0} degrees. */
  public void clearOffset() {
    manualOffsetDegrees = 0.0;
  }

  /**
   * Returns the current live trim offset, in degrees.
   *
   * @return live offset in degrees
   */
  public double getOffsetDegrees() {
    return manualOffsetDegrees;
  }

  /**
   * Returns a command that continuously holds {@code degrees} until interrupted.
   *
   * @param degrees target angle in degrees
   * @return hold command requiring this subsystem
   */
  public Command holdDegrees(double degrees) {
    return run(() -> setTargetDegrees(degrees));
  }

  /**
   * Returns a command that continuously tracks {@code degreesSupplier} until interrupted.
   *
   * @param degreesSupplier supplier of target angle in degrees
   * @return tracking command requiring this subsystem
   */
  public Command holdDegrees(DoubleSupplier degreesSupplier) {
    Objects.requireNonNull(degreesSupplier, "degreesSupplier");
    return run(() -> setTargetDegrees(degreesSupplier.getAsDouble()));
  }

  /**
   * Returns a command that continuously holds {@code angle} until interrupted.
   *
   * @param angle target angle
   * @return hold command requiring this subsystem
   */
  public Command holdAngle(Rotation2d angle) {
    Objects.requireNonNull(angle, "angle");
    return holdDegrees(angle.getDegrees());
  }

  /**
   * Returns a command that moves to {@code degrees} and finishes once {@link #isAtTarget()} holds.
   *
   * @param degrees target angle in degrees
   * @return go-to command requiring this subsystem
   */
  public Command goToDegrees(double degrees) {
    return holdDegrees(degrees).until(this::isAtTarget);
  }

  /**
   * Returns a command that moves to {@code degrees} at scaled cruise speed/acceleration and
   * finishes once {@link #isAtTarget()} holds.
   *
   * @param degrees target angle in degrees
   * @param velocityScale positive multiplier applied to configured cruise velocity
   * @param accelerationScale positive multiplier applied to configured acceleration
   * @return slow go-to command requiring this subsystem
   */
  public Command goToDegreesSlow(double degrees, double velocityScale, double accelerationScale) {
    return run(() -> setTargetDegreesSlow(degrees, velocityScale, accelerationScale))
        .until(this::isAtTarget);
  }

  /**
   * Returns a command that moves to {@code angle} and finishes once {@link #isAtTarget()} holds.
   *
   * @param angle target angle
   * @return go-to command requiring this subsystem
   */
  public Command goToAngle(Rotation2d angle) {
    Objects.requireNonNull(angle, "angle");
    return goToDegrees(angle.getDegrees());
  }

  /**
   * Returns a command that continuously tracks a shooter hood elevation from live {@link
   * ShotSolution} distances using {@code distanceToDegreesTable}.
   *
   * @param solutionSupplier supplier of the active {@link ShotSolution}
   * @param distanceToDegreesTable lookup table mapping virtual distance (m) to hood angle (deg)
   * @return tracking command requiring this subsystem
   */
  public Command trackShotSolution(
      Supplier<ShotSolution> solutionSupplier, InterpolatingTable distanceToDegreesTable) {
    Objects.requireNonNull(solutionSupplier, "solutionSupplier");
    Objects.requireNonNull(distanceToDegreesTable, "distanceToDegreesTable");
    return run(() -> {
      ShotSolution sol = solutionSupplier.get();
      double desired =
          (sol != null && sol.valid())
              ? distanceToDegreesTable.get(sol.virtualDistanceMeters())
              : targetDegrees - manualOffsetDegrees;
      setTargetDegrees(desired);
    });
  }

  /**
   * Returns a command that drives this mechanism gently into its hard stop, zeroes its angle, and
   * marks it homed on clean completion.
   *
   * @return hard-stop homing command
   * @throws IllegalStateException if no {@link HomingConfig} was configured
   */
  public Command homeCommand() {
    return homing.createHomeCommand(
        this, io::setVoltageIgnoringSoftLimits, this::resetPositionDegrees);
  }

  @Override
  protected void onPeriodic(double dtSeconds, double timestampSeconds) {
    homing.update(getVelocityDegreesPerSec(), getMaxStatorCurrentAmps(), dtSeconds);
  }

  @Override
  protected void logMechanismTelemetry() {
    String prefix = logPrefix();
    Logging.logDouble(prefix + "/AngleDeg", getAngleDegrees(), "deg", Logging.Destination.BOTH);
    Logging.logDouble(prefix + "/TargetDeg", targetDegrees, "deg", Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        prefix + "/VelocityDegPerS",
        getVelocityDegreesPerSec(),
        "deg/s",
        Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/AtTarget", isAtTarget(), Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/Homed", isHomed(), Logging.Destination.LOG_ONLY);
  }
}
