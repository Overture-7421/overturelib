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
 * Ready-to-use pivoting angle mechanism subsystem for single-jointed arms, wrists, folding intake
 * pivots, and adjustable shooter hoods.
 *
 * <p>Command angles directly in <strong>degrees</strong>. Automatically handles:
 *
 * <ul>
 *   <li><strong>Gravity compensation ({@code Arm_Cosine}):</strong> enabled by default so the motor
 *       applies {@code kG * cos(angle)} to hold up the arm's weight (strongest when sticking
 *       straight out at {@code 0 deg} horizontal, zero when pointing straight up at {@code 90
 *       deg}). Turn off for lightweight shooter hoods or horizontal pivots.
 *   <li><strong>Optional single absolute CANcoder:</strong> fused, remote, or boot-seeded so the
 *       arm remembers its angle after power-off.
 *   <li><strong>Soft travel limits &amp; hard-stop homing:</strong> clamps targets inside {@code
 *       [minAngleDegrees, maxAngleDegrees]} and stops the motor in firmware at both ends.
 *   <li><strong>Slow dynamic moves &amp; shooter hood tracking:</strong> includes non-blocking
 *       <em>Dynamic Motion Magic</em> slow moves ({@link #goToDegreesSlow}) for gentle game-piece
 *       compression, plus {@link #trackShotSolution} for aiming shooter hoods from {@link
 *       ShotSolution}.
 *   <li><strong>Full OvertureLib wiring:</strong> {@link com.overture.lib.energy.EnergyBudget},
 *       batched CAN reads, alerts, {@link Logging}, and SysId.
 * </ul>
 */
public class ArmMechanism extends BaseMechanism {
  /** Read-only configuration bundle for {@link ArmMechanism}, built via {@link #builder}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final double minAngleDegrees;
    private final double maxAngleDegrees;
    private final double startingAngleDegrees;
    private final double toleranceDegrees;
    private final HomingConfig homingConfig;

    /** Creates an immutable {@link ArmMechanism} configuration. */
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
     * Starts a fluent builder for configuring an {@link ArmMechanism}.
     *
     * @param name unique display name (for example {@code "Wrist"}, {@code "IntakePivot"}, or
     *     {@code "Hood"}, used for telemetry logs, alerts, and {@link
     *     com.overture.lib.energy.EnergyBudget})
     * @param leaderCanId CAN bus ID of the main (leader) TalonFX motor
     * @param canBus CAN bus where the motors and optional CANcoder are wired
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
     * Returns the lowest allowed angle (reverse soft limit), in degrees.
     *
     * @return minimum angle in degrees
     */
    public double minAngleDegrees() {
      return minAngleDegrees;
    }

    /**
     * Returns the highest allowed angle (forward soft limit), in degrees.
     *
     * @return maximum angle in degrees
     */
    public double maxAngleDegrees() {
      return maxAngleDegrees;
    }

    /**
     * Returns the angle (in degrees) used to initialize the motor sensor at startup, or {@code NaN}
     * if boot position is left untouched (or supplied by an absolute CANcoder).
     *
     * @return starting angle in degrees, or {@code NaN}
     */
    public double startingAngleDegrees() {
      return startingAngleDegrees;
    }

    /**
     * Returns how close (in degrees) the arm must be to its setpoint for {@link
     * ArmMechanism#isAtTarget()} to report {@code true}.
     *
     * @return arrival tolerance in degrees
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

    /**
     * Fluent builder for {@link ArmMechanism.Config}. Inherits shared follower, PID, feedforward,
     * Motion Magic, current-limit, and {@link com.overture.lib.energy.EnergyBudget} methods from
     * {@link MechanismBuilder}.
     */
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

      /** Starts an arm builder defaulting to Brake mode so the arm will not sag when idle. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Brake, CoastRequest.ALWAYS_BRAKE);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the total gearbox/chain reduction ratio from motor shaft to pivot axle (how many full
       * turns the motor spins for 1 full 360-degree turn of the arm -- for example, {@code 40.0}
       * for a 40:1 reduction).
       *
       * @param gearRatio positive motor-to-arm gear ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Sets the safe angular travel range {@code [minDegrees, maxDegrees]}. Every commanded angle
       * is clamped inside these bounds, and TalonFX <em>software limit switches</em> (soft limits)
       * automatically stop the motor at both ends so the arm cannot crash into the robot frame.
       *
       * @param minDegrees reverse (lowest) angle limit, in degrees
       * @param maxDegrees forward (highest) angle limit, in degrees (must exceed {@code
       *     minDegrees})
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
       * Tells the arm what angle (in degrees) it physically starts at when the robot turns on (for
       * example, {@code 0.0} when horizontal or {@code 80.0} when stowed upright). Ignored if an
       * absolute CANcoder is attached; if omitted, keeps whatever position the motor already
       * reports.
       *
       * @param angleDegrees initial known angle in degrees
       * @return this builder
       */
      public Builder startingAngleDegrees(double angleDegrees) {
        this.startingAngleDegrees = angleDegrees;
        return this;
      }

      /**
       * Sets the arrival <em>tolerance</em> (in degrees) -- how close the arm must get to its
       * target angle before {@link ArmMechanism#isAtTarget()} returns {@code true} and {@link
       * ArmMechanism#goToDegrees(double)} finishes (default {@code 2.0 deg}).
       *
       * @param toleranceDegrees non-negative angular tolerance in degrees
       * @return this builder
       */
      public Builder toleranceDegrees(double toleranceDegrees) {
        this.toleranceDegrees = Math.max(0.0, toleranceDegrees);
        return this;
      }

      /**
       * Turns Phoenix 6 {@code Arm_Cosine} <em>gravity compensation</em> on or off (on by default).
       * When on, the controller multiplies your {@code kG} gain by {@code cos(angle)} so it pushes
       * hardest against gravity when the arm is sticking straight out horizontally ({@code 0 deg})
       * and zero when pointing straight up ({@code 90 deg}). Set {@code false} for lightweight
       * shooter hoods or horizontal pivots where gravity does not pull against the shaft.
       *
       * @param enabled {@code true} for {@code Arm_Cosine} gravity compensation, {@code false} for
       *     gravity-free mechanisms
       * @return this builder
       */
      public Builder gravityCompensation(boolean enabled) {
        this.gravityCompensation = enabled;
        return this;
      }

      /**
       * Configures <em>Motion Magic</em> smooth speed profiling in degrees per second (easier to
       * read than {@link #motionMagic(double, double)}, which takes full rotations per second).
       *
       * @param cruiseDegPerSec top cruising speed in degrees per second (for example, {@code 360} =
       *     1 full turn/sec)
       * @param accelDegPerSec2 ramp-up and slowdown acceleration in degrees per second squared
       * @return this builder
       */
      public Builder motionMagicDegrees(double cruiseDegPerSec, double accelDegPerSec2) {
        return motionMagic(
            MechanismMath.degreesToRotations(cruiseDegPerSec),
            MechanismMath.degreesToRotations(accelDegPerSec2));
      }

      /**
       * Enables or disables TalonFX <em>software limit switches</em> (soft limits) at {@code
       * [minAngleDegrees, maxAngleDegrees]} (enabled by default).
       *
       * @param enabled {@code true} to enforce soft limits in motor firmware
       * @return this builder
       */
      public Builder softLimitsEnabled(boolean enabled) {
        this.softLimitsEnabled = enabled;
        return this;
      }

      /**
       * Attaches an optional single absolute CANcoder (fused, remote, or startup-seeded) so the
       * pivot knows its real angle immediately on power-up without homing.
       *
       * @param absoluteEncoder absolute CANcoder configuration
       * @return this builder
       */
      public Builder absoluteEncoder(AbsoluteEncoderConfig absoluteEncoder) {
        this.absoluteEncoder = absoluteEncoder;
        return this;
      }

      /**
       * Configures <em>hard-stop homing</em> (gently driving into a physical zero stop and
       * resetting angle) for {@link ArmMechanism#homeCommand()} (commonly used on shooter hoods).
       *
       * @param homingConfig hard-stop homing thresholds and settle time
       * @return this builder
       */
      public Builder homing(HomingConfig homingConfig) {
        this.homingConfig = homingConfig;
        return this;
      }

      /**
       * Validates all settings and creates the immutable {@link Config}.
       *
       * @return validated arm configuration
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
   * Creates an {@code ArmMechanism} wired to real Phoenix 6 motors and optional CANcoder.
   *
   * @param config arm configuration built via {@link Config#builder}
   */
  public ArmMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Internal test constructor injecting fake IO, clock, and robot-enabled supplier. */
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
   * Commands the arm to pivot smoothly to {@code degrees} using <em>Motion Magic</em> profiling
   * (clamped inside the configured limits and shifted by any live trim offset).
   *
   * @param degrees desired mechanism angle in degrees
   */
  public void setTargetDegrees(double degrees) {
    setTargetDegrees(degrees, 0.0);
  }

  /**
   * Commands the arm to {@code degrees} using Motion Magic while adding an extra <em>arbitrary
   * feedforward</em> voltage (for example, extra lift volts when holding a heavy game piece).
   *
   * @param degrees desired mechanism angle in degrees (clamped to configured range)
   * @param arbitraryFeedForwardVolts extra voltage added on top of PID and normal feedforward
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
   * Moves the arm to {@code degrees} at a temporarily slower speed and gentler acceleration using
   * Phoenix 6 <em>Dynamic Motion Magic</em> (for example, gently compressing a game piece or
   * folding an intake slowly) with zero blocking CAN configuration writes.
   *
   * @param degrees desired mechanism angle in degrees
   * @param velocityScale fraction/multiplier of configured cruise speed (e.g. {@code 0.3} = 30%)
   * @param accelerationScale fraction/multiplier of configured acceleration (e.g. {@code 0.3})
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
   * Commands the arm to pivot smoothly to {@code angle} (WPILib {@link Rotation2d} convenience
   * overload of {@link #setTargetDegrees(double)}).
   *
   * @param angle desired mechanism angle
   */
  public void setTargetAngle(Rotation2d angle) {
    setTargetDegrees(Objects.requireNonNull(angle, "angle").getDegrees());
  }

  /**
   * Returns the arm's current measured angle, in degrees.
   *
   * @return measured angle in degrees
   */
  public double getAngleDegrees() {
    return MechanismMath.rotationsToDegrees(inputs.positionMechanismUnits);
  }

  /**
   * Returns the arm's current measured angle as a WPILib {@link Rotation2d}.
   *
   * @return measured angle
   */
  public Rotation2d getAngle() {
    return Rotation2d.fromDegrees(getAngleDegrees());
  }

  /**
   * Returns how fast the arm is currently pivoting, in degrees per second.
   *
   * @return measured angular speed in deg/s
   */
  public double getVelocityDegreesPerSec() {
    return MechanismMath.rpsToDegreesPerSec(inputs.velocityMechanismUnitsPerSec);
  }

  /**
   * Returns the angle setpoint the arm is currently trying to reach, in degrees.
   *
   * @return active target angle in degrees
   */
  public double getTargetDegrees() {
    return targetDegrees;
  }

  /**
   * Returns how far the arm still is from its target ({@code |target - actual|}), in degrees.
   *
   * @return absolute angular error in degrees
   */
  public double getErrorDegrees() {
    return Math.abs(targetDegrees - getAngleDegrees());
  }

  /**
   * Returns where the arm sits across its full travel as a 0-to-1 fraction ({@code 0.0} at {@code
   * minAngleDegrees}, {@code 1.0} at {@code maxAngleDegrees}).
   *
   * @return normalized fraction in {@code [0.0, 1.0]}
   */
  public double getNormalizedPosition() {
    return MechanismMath.normalizedFraction(
        getAngleDegrees(), config.minAngleDegrees(), config.maxAngleDegrees());
  }

  /**
   * Returns 0-to-1 progress between any two custom angles {@code startDegrees} ({@code 0.0}) and
   * {@code endDegrees} ({@code 1.0}), even when {@code startDegrees > endDegrees} (for example, an
   * intake pivot stowed upright at {@code 80 deg} and deployed to the floor at {@code 4 deg} gives
   * {@code 0.0} stowed and {@code 1.0} deployed for dynamic chassis center-of-mass tracking).
   *
   * @param startDegrees angle that should report {@code 0.0}
   * @param endDegrees angle that should report {@code 1.0}
   * @return normalized fraction clamped to {@code [0.0, 1.0]}
   */
  public double getFractionBetween(double startDegrees, double endDegrees) {
    return MechanismMath.normalizedFraction(getAngleDegrees(), startDegrees, endDegrees);
  }

  /**
   * Returns {@code true} when homed and within configured angular tolerance of the active setpoint.
   *
   * @return {@code true} when settled at target angle
   */
  public boolean isAtTarget() {
    return homing.isHomed()
        && MechanismMath.isWithinTolerance(
            getAngleDegrees(), targetDegrees, config.toleranceDegrees());
  }

  /**
   * Returns {@code true} when homed and within tolerance of {@code angleDegrees} (clamped inside
   * travel limits).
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
   * Returns {@code true} when {@code solution} is valid and this hood/pivot is within tolerance of
   * the angle looked up from {@code distanceToDegreesTable} for the shot's motion-adjusted virtual
   * distance. Use this inside your shooter readiness gate before feeding the indexer.
   *
   * @param solution current shoot-on-the-move {@link ShotSolution} (may be {@code null})
   * @param distanceToDegreesTable lookup table mapping shot distance (meters) to hood angle (deg)
   * @return {@code true} when hood angle matches the active shot solution
   */
  public boolean isAtAngleFor(ShotSolution solution, InterpolatingTable distanceToDegreesTable) {
    Objects.requireNonNull(distanceToDegreesTable, "distanceToDegreesTable");
    if (solution == null || !solution.valid()) {
      return false;
    }
    return isAtAngleDegrees(distanceToDegreesTable.get(solution.virtualDistanceMeters()));
  }

  /**
   * Returns {@code true} if the mechanism's zero angle is trusted (always {@code true} unless
   * {@link HomingConfig} requires homing before moving).
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Manually tells the arm "you are currently at {@code degrees}" and marks it homed.
   *
   * @param degrees known physical angle right now, in degrees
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
   * Shifts all future angle targets by {@code deltaDegrees} (live <em>trim offset</em> so an
   * operator can nudge a shooter hood or wrist angle by +/-1 degree during a match).
   *
   * @param deltaDegrees incremental angle trim in degrees
   */
  public void addOffsetDegrees(double deltaDegrees) {
    if (Double.isFinite(deltaDegrees)) {
      manualOffsetDegrees += deltaDegrees;
    }
  }

  /** Resets any live operator trim offset back to {@code 0.0} degrees. */
  public void clearOffset() {
    manualOffsetDegrees = 0.0;
  }

  /**
   * Returns the current live operator trim offset, in degrees.
   *
   * @return active trim offset in degrees
   */
  public double getOffsetDegrees() {
    return manualOffsetDegrees;
  }

  /**
   * Returns a command that moves the arm to {@code degrees} and holds it there continuously until
   * interrupted (ideal for button holds and default stow commands).
   *
   * @param degrees target angle in degrees
   * @return continuous hold command requiring this subsystem
   */
  public Command holdDegrees(double degrees) {
    return run(() -> setTargetDegrees(degrees));
  }

  /**
   * Returns a command that continuously tracks a changing angle from {@code degreesSupplier} until
   * interrupted.
   *
   * @param degreesSupplier supplier returning desired angle in degrees every 20 ms tick
   * @return continuous tracking command requiring this subsystem
   */
  public Command holdDegrees(DoubleSupplier degreesSupplier) {
    Objects.requireNonNull(degreesSupplier, "degreesSupplier");
    return run(() -> setTargetDegrees(degreesSupplier.getAsDouble()));
  }

  /**
   * Returns a command that holds {@code angle} continuously until interrupted.
   *
   * @param angle target angle
   * @return continuous hold command requiring this subsystem
   */
  public Command holdAngle(Rotation2d angle) {
    Objects.requireNonNull(angle, "angle");
    return holdDegrees(angle.getDegrees());
  }

  /**
   * Returns a command that pivots to {@code degrees} and automatically finishes once {@link
   * #isAtTarget()} becomes {@code true} (ideal for autonomous sequences).
   *
   * @param degrees target angle in degrees
   * @return go-to command that finishes on arrival
   */
  public Command goToDegrees(double degrees) {
    return holdDegrees(degrees).until(this::isAtTarget);
  }

  /**
   * Returns a command that pivots gently to {@code degrees} using scaled Dynamic Motion Magic speed
   * and acceleration, finishing once {@link #isAtTarget()} becomes {@code true}.
   *
   * @param degrees target angle in degrees
   * @param velocityScale fraction/multiplier of configured cruise speed (e.g. {@code 0.3})
   * @param accelerationScale fraction/multiplier of configured acceleration (e.g. {@code 0.3})
   * @return slow go-to command that finishes on arrival
   */
  public Command goToDegreesSlow(double degrees, double velocityScale, double accelerationScale) {
    return run(() -> setTargetDegreesSlow(degrees, velocityScale, accelerationScale))
        .until(this::isAtTarget);
  }

  /**
   * Returns a command that pivots to {@code angle} and finishes once {@link #isAtTarget()} holds.
   *
   * @param angle target angle
   * @return go-to command that finishes on arrival
   */
  public Command goToAngle(Rotation2d angle) {
    Objects.requireNonNull(angle, "angle");
    return goToDegrees(angle.getDegrees());
  }

  /**
   * Returns a command that continuously adjusts a shooter hood's angle from live {@link
   * ShotSolution} distances looked up in {@code distanceToDegreesTable} (holding the last valid
   * angle if the solution briefly becomes invalid).
   *
   * @param solutionSupplier supplier providing the latest {@link ShotSolution}
   * @param distanceToDegreesTable lookup table mapping shot distance (meters) to hood angle (deg)
   * @return continuous hood-tracking command requiring this subsystem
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
   * Returns a command that runs <em>hard-stop homing</em>: gently drives the arm/hood into its
   * physical zero stop (temporarily ignoring soft limits), waits until contact settles, stops the
   * motor, resets angle to {@code homedPositionUnits}, and marks it homed.
   *
   * @return hard-stop homing command
   * @throws IllegalStateException if {@link Config.Builder#homing(HomingConfig)} was not called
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
