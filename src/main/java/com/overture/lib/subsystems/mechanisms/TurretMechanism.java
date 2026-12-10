// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.subsystems.swerve.CoastRequest;
import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Ready-to-use azimuthal turret subsystem supporting limited overlap wrap-around turrets (e.g.
 * 420-degree {@code [-205, +205] deg} or asymmetric limits), continuous 360-degree slip-ring
 * turrets, single absolute CANcoders, and Vernier / Chinese Remainder Theorem (CRT) dual-CANcoder
 * absolute position seeding and fault detection (as used on v1 turreted Shelby and Overture
 * Katana).
 *
 * <p>Uses hybrid motion control: smooth {@code MotionMagicVoltage} for large wraps ({@code |error|
 * > wrapProfileThresholdDeg}) and velocity-feedforward {@code PositionVoltage} for tight sub-degree
 * tracking while driving and spinning freely. Integrates directly with {@link ShotSolution}, {@link
 * com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId.
 */
public class TurretMechanism extends BaseMechanism {
  /** Immutable declarative configuration for {@link TurretMechanism}. */
  public static final class Config {
    private final MechanismMotorConfig motorConfig;
    private final boolean continuous;
    private final double minAngleDegrees;
    private final double maxAngleDegrees;
    private final double startingAngleDegrees;
    private final double wrapHysteresisDegrees;
    private final double wrapProfileThresholdDegrees;
    private final double targetDeadbandDegrees;
    private final double toleranceDegrees;
    private final double cableForwardZoneDegrees;
    private final double cableReverseZoneDegrees;
    private final double cableSpringVolts;
    private final DualEncoderConfig dualEncoderConfig;
    private final HomingConfig homingConfig;

    /** Constructs a resolved {@link TurretMechanism} configuration. */
    private Config(
        MechanismMotorConfig motorConfig,
        boolean continuous,
        double minAngleDegrees,
        double maxAngleDegrees,
        double startingAngleDegrees,
        double wrapHysteresisDegrees,
        double wrapProfileThresholdDegrees,
        double targetDeadbandDegrees,
        double toleranceDegrees,
        double cableForwardZoneDegrees,
        double cableReverseZoneDegrees,
        double cableSpringVolts,
        DualEncoderConfig dualEncoderConfig,
        HomingConfig homingConfig) {
      this.motorConfig = motorConfig;
      this.continuous = continuous;
      this.minAngleDegrees = minAngleDegrees;
      this.maxAngleDegrees = maxAngleDegrees;
      this.startingAngleDegrees = startingAngleDegrees;
      this.wrapHysteresisDegrees = wrapHysteresisDegrees;
      this.wrapProfileThresholdDegrees = wrapProfileThresholdDegrees;
      this.targetDeadbandDegrees = targetDeadbandDegrees;
      this.toleranceDegrees = toleranceDegrees;
      this.cableForwardZoneDegrees = cableForwardZoneDegrees;
      this.cableReverseZoneDegrees = cableReverseZoneDegrees;
      this.cableSpringVolts = cableSpringVolts;
      this.dualEncoderConfig = dualEncoderConfig;
      this.homingConfig = homingConfig;
    }

    /**
     * Starts a fluent builder for a {@link TurretMechanism}.
     *
     * @param name unique mechanism display name (used for telemetry, alerts, and EnergyBudget)
     * @param leaderCanId CAN ID of the leader TalonFX
     * @param canBus CAN bus hosting the turret motor and optional CANcoders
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
     * Returns {@code true} if configured for unlimited continuous 360-degree slip-ring rotation.
     *
     * @return {@code true} for continuous mode
     */
    public boolean continuous() {
      return continuous;
    }

    /**
     * Returns the reverse soft limit in degrees (ignored in continuous mode).
     *
     * @return minimum angle in degrees
     */
    public double minAngleDegrees() {
      return minAngleDegrees;
    }

    /**
     * Returns the forward soft limit in degrees (ignored in continuous mode).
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
     * Returns the wrap-branch switching hysteresis penalty, in degrees.
     *
     * @return wrap hysteresis in degrees
     */
    public double wrapHysteresisDegrees() {
      return wrapHysteresisDegrees;
    }

    /**
     * Returns the angular error threshold above which Motion Magic profiling takes over, in
     * degrees.
     *
     * @return Motion Magic switchover threshold in degrees
     */
    public double wrapProfileThresholdDegrees() {
      return wrapProfileThresholdDegrees;
    }

    /**
     * Returns the target setpoint deadband suppressing tiny tracking noise, in degrees.
     *
     * @return target deadband in degrees
     */
    public double targetDeadbandDegrees() {
      return targetDeadbandDegrees;
    }

    /**
     * Returns the closed-loop aiming tolerance, in degrees.
     *
     * @return aiming tolerance in degrees
     */
    public double toleranceDegrees() {
      return toleranceDegrees;
    }

    /**
     * Returns the optional Vernier / CRT dual-encoder configuration, or {@code null}.
     *
     * @return optional {@link DualEncoderConfig}
     */
    public DualEncoderConfig dualEncoderConfig() {
      return dualEncoderConfig;
    }

    /**
     * Returns the optional hard-stop homing configuration, or {@code null}.
     *
     * @return optional {@link HomingConfig}
     */
    public HomingConfig homingConfig() {
      return homingConfig;
    }

    /** Fluent builder for {@link TurretMechanism.Config}. */
    public static final class Builder extends MechanismBuilder<Builder> {
      private double gearRatio = 1.0;
      private boolean continuous = false;
      private double minAngleDegrees = -180.0;
      private double maxAngleDegrees = 180.0;
      private double startingAngleDegrees = Double.NaN;
      private double wrapHysteresisDegrees = 12.0;
      private double wrapProfileThresholdDegrees = 20.0;
      private double targetDeadbandDegrees = 0.20;
      private double toleranceDegrees = 3.0;
      private double cableForwardZoneDegrees = 0.0;
      private double cableReverseZoneDegrees = 0.0;
      private double cableSpringVolts = 0.0;
      private AbsoluteEncoderConfig singleEncoder = null;
      private DualEncoderConfig dualEncoders = null;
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
       * Sets the motor-to-turret gear reduction ratio (motor rotor rotations per turret rotation).
       *
       * @param gearRatio positive gear reduction ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Configures a limited turret with soft limits {@code [minDegrees, maxDegrees]} (supports
       * overlap turrets like {@code [-205, 205]}, asymmetric limits like {@code [-219, 207]}, and
       * less-than-360-deg turrets with a dead zone).
       *
       * @param minDegrees reverse soft limit in degrees
       * @param maxDegrees forward soft limit in degrees
       * @return this builder
       */
      public Builder rangeDegrees(double minDegrees, double maxDegrees) {
        if (!Double.isFinite(minDegrees)
            || !Double.isFinite(maxDegrees)
            || maxDegrees <= minDegrees) {
          throw new IllegalArgumentException(
              "Invalid turret rangeDegrees: [" + minDegrees + ", " + maxDegrees + "]");
        }
        this.continuous = false;
        this.minAngleDegrees = minDegrees;
        this.maxAngleDegrees = maxDegrees;
        return this;
      }

      /**
       * Configures an unlimited continuous 360-degree slip-ring turret that always takes the
       * shortest angular path without software limits.
       *
       * @return this builder
       */
      public Builder continuous() {
        this.continuous = true;
        return this;
      }

      /**
       * Seeds the motor encoder to {@code angleDegrees} at startup when no absolute encoder or
       * dual-encoder pair is configured.
       *
       * @param angleDegrees initial known angle in degrees
       * @return this builder
       */
      public Builder startingAngleDegrees(double angleDegrees) {
        this.startingAngleDegrees = angleDegrees;
        return this;
      }

      /**
       * Sets the branch-switching hysteresis penalty near overlap boundaries, in degrees (default
       * {@code 12.0 deg}).
       *
       * @param hysteresisDegrees non-negative hysteresis in degrees
       * @return this builder
       */
      public Builder wrapHysteresisDegrees(double hysteresisDegrees) {
        this.wrapHysteresisDegrees = Math.max(0.0, hysteresisDegrees);
        return this;
      }

      /**
       * Sets the error threshold above which Motion Magic profiling is used instead of direct
       * velocity-feedforward position tracking, in degrees (default {@code 20.0 deg}).
       *
       * @param thresholdDegrees non-negative threshold in degrees
       * @return this builder
       */
      public Builder wrapProfileThresholdDegrees(double thresholdDegrees) {
        this.wrapProfileThresholdDegrees = Math.max(0.0, thresholdDegrees);
        return this;
      }

      /**
       * Sets the target deadband suppressing tiny setpoint jitter during continuous tracking, in
       * degrees (default {@code 0.20 deg}).
       *
       * @param deadbandDegrees non-negative deadband in degrees
       * @return this builder
       */
      public Builder targetDeadbandDegrees(double deadbandDegrees) {
        this.targetDeadbandDegrees = Math.max(0.0, deadbandDegrees);
        return this;
      }

      /**
       * Sets the angular aiming tolerance for {@link TurretMechanism#isAimed()}, in degrees.
       *
       * @param toleranceDegrees non-negative tolerance in degrees
       * @return this builder
       */
      public Builder toleranceDegrees(double toleranceDegrees) {
        this.toleranceDegrees = Math.max(0.0, toleranceDegrees);
        return this;
      }

      /**
       * Configures Motion Magic cruise velocity and acceleration in degrees per second.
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
       * Configures optional cable-chain spring compensation feedforward applied when wrapped beyond
       * {@code forwardZoneDeg} or {@code reverseZoneDeg}.
       *
       * @param forwardZoneDeg positive threshold beyond which {@code +springVolts} applies
       * @param reverseZoneDeg negative threshold beyond which {@code -springVolts} applies
       * @param springVolts voltage feedforward magnitude in volts
       * @return this builder
       */
      public Builder cableSpringCompensation(
          double forwardZoneDeg, double reverseZoneDeg, double springVolts) {
        this.cableForwardZoneDegrees = forwardZoneDeg;
        this.cableReverseZoneDegrees = reverseZoneDeg;
        this.cableSpringVolts = springVolts;
        return this;
      }

      /**
       * Attaches a single absolute CANcoder (mutually exclusive with {@link #dualEncoders}).
       *
       * @param singleEncoder single absolute encoder configuration
       * @return this builder
       */
      public Builder singleEncoder(AbsoluteEncoderConfig singleEncoder) {
        this.singleEncoder = singleEncoder;
        return this;
      }

      /**
       * Attaches a Vernier / CRT dual-CANcoder pair for multi-turn absolute startup seeding and
       * continuous slipped-gear fault monitoring (mutually exclusive with {@link #singleEncoder}).
       *
       * @param dualEncoders dual-encoder gear and CANcoder configuration
       * @return this builder
       */
      public Builder dualEncoders(DualEncoderConfig dualEncoders) {
        this.dualEncoders = dualEncoders;
        return this;
      }

      /**
       * Configures optional hard-stop homing for {@link TurretMechanism#homeCommand()}.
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
       * @return immutable turret configuration
       * @throws IllegalStateException if both single and dual encoders are configured, or if a
       *     bounded dual-encoder pair cannot uniquely disambiguate the configured travel span
       */
      public Config build() {
        validateEncoders();
        MechanismMotorConfig motor =
            new MechanismMotorConfig(
                this,
                gearRatio,
                null,
                !continuous,
                MechanismMath.degreesToRotations(maxAngleDegrees),
                !continuous,
                MechanismMath.degreesToRotations(minAngleDegrees),
                singleEncoder);
        return new Config(
            motor,
            continuous,
            minAngleDegrees,
            maxAngleDegrees,
            startingAngleDegrees,
            wrapHysteresisDegrees,
            wrapProfileThresholdDegrees,
            targetDeadbandDegrees,
            toleranceDegrees,
            cableForwardZoneDegrees,
            cableReverseZoneDegrees,
            cableSpringVolts,
            dualEncoders,
            homingConfig);
      }

      /** Validates single-vs-dual encoder exclusivity and CRT travel-span disambiguation. */
      private void validateEncoders() {
        if (singleEncoder != null && dualEncoders != null) {
          throw new IllegalStateException(
              "TurretMechanism.Config cannot specify both singleEncoder and dualEncoders");
        }
        if (dualEncoders != null && !continuous) {
          double span = maxAngleDegrees - minAngleDegrees;
          double uniqueSpan = dualEncoders.uniqueRangeDegrees();
          if (uniqueSpan + 1e-6 < span) {
            throw new IllegalStateException(
                "DualEncoder unique range ("
                    + uniqueSpan
                    + " deg) is smaller than turret travel span ("
                    + span
                    + " deg)");
          }
        }
      }
    }
  }

  private final Config config;
  private final MechanismHomingHelper homing;
  private final DualEncoderTracker dualEncoderTracker;

  private double targetDegrees = 0.0;
  private double targetRateDegPerSec = 0.0;
  private double manualOffsetDegrees = 0.0;
  private boolean targetReachable = true;
  private boolean wrapping = false;

  /**
   * Constructs a {@code TurretMechanism} wired to live Phoenix 6 hardware (including dual absolute
   * CANcoders when {@link DualEncoderConfig} is supplied).
   *
   * @param config declarative turret configuration built via {@link Config#builder}
   */
  public TurretMechanism(Config config) {
    this(
        Objects.requireNonNull(config, "config"),
        new PhoenixMechanismIO(config.motorConfig()),
        config.dualEncoderConfig() != null
            ? new PhoenixDualEncoderIO(config.dualEncoderConfig(), config.motorConfig().canBus())
            : null,
        defaultClock(),
        defaultEnabledSupplier());
  }

  /** Package-private constructor injecting IO seams, clock, and enabled state for unit tests. */
  TurretMechanism(
      Config config,
      MechanismIO io,
      DualEncoderIO dualEncoderIO,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    super(
        Objects.requireNonNull(config, "config").motorConfig(), io, clockSeconds, enabledSupplier);
    this.config = config;
    this.homing = new MechanismHomingHelper(config.homingConfig());
    this.dualEncoderTracker =
        (config.dualEncoderConfig() != null && dualEncoderIO != null)
            ? new DualEncoderTracker(
                config.motorConfig().name(), config.dualEncoderConfig(), dualEncoderIO)
            : null;
    initializeStartingPosition();
  }

  /** Seeds startup turret angle from dual encoders, explicit starting angle, or current motor. */
  private void initializeStartingPosition() {
    if (dualEncoderTracker != null) {
      if (!reseedFromEncoders()) {
        targetDegrees = clampAngle(getAngleDegrees());
      }
      return;
    }
    if (Double.isFinite(config.startingAngleDegrees())
        && config.motorConfig().absoluteEncoder() == null) {
      resetPositionDegrees(config.startingAngleDegrees());
    } else {
      targetDegrees = clampAngle(getAngleDegrees());
    }
  }

  /**
   * Commands a direct bounded (or continuous) turret angle in degrees using profiled Motion Magic.
   *
   * @param degrees target unwrapped angle in degrees
   */
  public void setTargetDegrees(double degrees) {
    double clamped = clampAngle(degrees + manualOffsetDegrees);
    targetDegrees = clamped;
    targetRateDegPerSec = 0.0;
    targetReachable = true;
    wrapping = true;
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    io.setMotionMagicPosition(MechanismMath.degreesToRotations(clamped), cableFeedForwardVolts());
  }

  /**
   * Commands the turret to track a desired robot-relative heading with automatic wrap-around,
   * overlap hysteresis, deadband suppression, and hybrid Motion Magic / velocity-FF position
   * control.
   *
   * @param desiredRobotRelative desired robot-relative heading
   */
  public void setTargetRobotRelative(Rotation2d desiredRobotRelative) {
    setTargetRobotRelative(desiredRobotRelative, 0.0);
  }

  /**
   * Commands the turret to track a desired robot-relative heading with angular velocity
   * feedforward, automatic wrap-around, and hybrid Motion Magic / position tracking.
   *
   * @param desiredRobotRelative desired robot-relative heading
   * @param velocityRadPerSec robot-relative turret velocity feedforward, in rad/s
   */
  public void setTargetRobotRelative(Rotation2d desiredRobotRelative, double velocityRadPerSec) {
    Objects.requireNonNull(desiredRobotRelative, "desiredRobotRelative");
    TurretMath.WrapResult wrap =
        TurretMath.chooseWrappedSetpoint(
            desiredRobotRelative.getDegrees() + manualOffsetDegrees,
            targetDegrees,
            config.minAngleDegrees(),
            config.maxAngleDegrees(),
            config.wrapHysteresisDegrees(),
            config.continuous());
    targetReachable = wrap.reachable();
    targetDegrees =
        TurretMath.applyDeadband(
            wrap.setpointDegrees(), targetDegrees, config.targetDeadbandDegrees());
    double velRps =
        Double.isFinite(velocityRadPerSec)
            ? MechanismMath.radiansPerSecToRps(velocityRadPerSec)
            : 0.0;
    targetRateDegPerSec = MechanismMath.rpsToDegreesPerSec(velRps);
    dispatchHybridControl(targetDegrees, velRps);
  }

  /**
   * Commands the turret to track a field-relative heading given the robot's current chassis heading
   * and optional robot-relative turret velocity feedforward.
   *
   * @param desiredFieldHeading desired field-relative muzzle heading
   * @param chassisHeading current field-relative robot heading
   * @param turretVelocityRadPerSec robot-relative turret angular velocity feedforward, in rad/s
   */
  public void setTargetFieldRelative(
      Rotation2d desiredFieldHeading, Rotation2d chassisHeading, double turretVelocityRadPerSec) {
    Objects.requireNonNull(desiredFieldHeading, "desiredFieldHeading");
    Objects.requireNonNull(chassisHeading, "chassisHeading");
    double relDeg = TurretMath.fieldToRobotRelativeDegrees(desiredFieldHeading, chassisHeading);
    setTargetRobotRelative(Rotation2d.fromDegrees(relDeg), turretVelocityRadPerSec);
  }

  /**
   * Re-reads the configured Vernier / CRT dual-CANcoder pair and re-seeds the motor encoder if the
   * reading is valid and within residual tolerance.
   *
   * @return {@code true} if dual encoders produced a valid reading and seeded the motor encoder
   */
  public boolean reseedFromEncoders() {
    if (dualEncoderTracker == null) {
      return false;
    }
    DualEncoderMath.Solution sol =
        dualEncoderTracker.poll(config.minAngleDegrees(), config.maxAngleDegrees());
    if (!sol.valid()) {
      return false;
    }
    resetPositionDegrees(sol.angleDegrees());
    return true;
  }

  /**
   * Resets the internal turret motor angle to {@code degrees} and marks the turret homed.
   *
   * @param degrees known physical turret angle in degrees
   */
  public void resetPositionDegrees(double degrees) {
    double clamped = clampAngle(degrees);
    double rotations = MechanismMath.degreesToRotations(clamped);
    io.setSensorPosition(rotations);
    inputs.positionMechanismUnits = rotations;
    targetDegrees = clamped;
    homing.markHomed();
  }

  /**
   * Returns the latest measured robot-relative turret angle, in degrees.
   *
   * @return turret angle in degrees
   */
  public double getAngleDegrees() {
    return MechanismMath.rotationsToDegrees(inputs.positionMechanismUnits);
  }

  /**
   * Returns the latest measured robot-relative turret angle as a {@link Rotation2d}.
   *
   * @return robot-relative turret angle
   */
  public Rotation2d getAngle() {
    return Rotation2d.fromDegrees(getAngleDegrees());
  }

  /**
   * Returns the field-relative heading the turret barrel is physically pointing right now.
   *
   * @param chassisHeading current field-relative robot chassis heading
   * @return field-relative muzzle heading
   */
  public Rotation2d getFieldMuzzleHeading(Rotation2d chassisHeading) {
    return TurretMath.robotRelativeToFieldHeading(
        Objects.requireNonNull(chassisHeading, "chassisHeading"), getAngleDegrees());
  }

  /**
   * Returns the latest measured turret angular velocity, in degrees per second.
   *
   * @return angular velocity in degrees per second
   */
  public double getVelocityDegreesPerSec() {
    return MechanismMath.rpsToDegreesPerSec(inputs.velocityMechanismUnitsPerSec);
  }

  /**
   * Returns the active unwrapped target angle, in degrees.
   *
   * @return target angle in degrees
   */
  public double getTargetDegrees() {
    return targetDegrees;
  }

  /**
   * Returns the latest commanded target angular velocity feedforward, in degrees per second.
   *
   * @return target angular velocity in degrees per second
   */
  public double getTargetRateDegreesPerSec() {
    return targetRateDegPerSec;
  }

  /**
   * Returns {@code true} when homed, target is reachable (outside any dead zone), and measured
   * angle is within configured aiming tolerance of the active setpoint.
   *
   * @return {@code true} when aimed at target
   */
  public boolean isAimed() {
    return homing.isHomed()
        && targetReachable
        && MechanismMath.isWithinTolerance(
            getAngleDegrees(), targetDegrees, config.toleranceDegrees());
  }

  /**
   * Alias for {@link #isAimed()} matching other positional mechanisms.
   *
   * @return {@code true} when settled at target
   */
  public boolean isAtTarget() {
    return isAimed();
  }

  /**
   * Returns {@code true} when the latest desired target lies within physical travel limits (always
   * {@code true} for continuous or {@code >= 360 deg} overlap turrets).
   *
   * @return {@code true} when the latest target is reachable
   */
  public boolean isTargetReachable() {
    return targetReachable;
  }

  /**
   * Returns {@code true} when the turret is currently executing a large profiled Motion Magic wrap.
   *
   * @return {@code true} during large wrap slews
   */
  public boolean isWrapping() {
    return wrapping;
  }

  /**
   * Returns {@code true} when dual encoders (if configured) are connected and agreeing within
   * residual tolerance (always {@code true} when dual encoders are not configured).
   *
   * @return {@code true} when dual-encoder health checks pass
   */
  public boolean isEncoderHealthy() {
    return dualEncoderTracker == null || dualEncoderTracker.isHealthy();
  }

  /**
   * Returns the latest Vernier / CRT dual-encoder solution if dual encoders are configured.
   *
   * @return optional latest {@link DualEncoderMath.Solution}
   */
  public Optional<DualEncoderMath.Solution> getLastDualEncoderSolution() {
    return dualEncoderTracker == null ? Optional.empty() : dualEncoderTracker.getLastSolution();
  }

  /**
   * Returns whether this turret has been homed.
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Adds a live match trim offset to subsequent aim targets, in degrees.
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
   * Returns a command that continuously tracks live {@link ShotSolution} aim headings and
   * robot-relative turret velocity feedforwards.
   *
   * @param solutionSupplier supplier of the active {@link ShotSolution}
   * @param chassisHeadingSupplier supplier of the current field-relative robot heading
   * @return continuous shot-tracking command requiring this subsystem
   */
  public Command trackSolution(
      Supplier<ShotSolution> solutionSupplier, Supplier<Rotation2d> chassisHeadingSupplier) {
    Objects.requireNonNull(solutionSupplier, "solutionSupplier");
    Objects.requireNonNull(chassisHeadingSupplier, "chassisHeadingSupplier");
    return run(() -> {
      ShotSolution sol = solutionSupplier.get();
      if (sol != null && sol.valid()) {
        setTargetFieldRelative(
            sol.aimHeading(), chassisHeadingSupplier.get(), sol.turretAimRateRadPerSec());
      }
    });
  }

  /**
   * Returns a command that continuously tracks a field-relative heading supplier with velocity
   * feedforward.
   *
   * @param fieldHeadingSupplier supplier of desired field-relative muzzle heading
   * @param turretOmegaRadPerSecSupplier supplier of robot-relative angular velocity feedforward
   * @param chassisHeadingSupplier supplier of current field-relative chassis heading
   * @return continuous field-heading tracking command requiring this subsystem
   */
  public Command trackFieldHeading(
      Supplier<Rotation2d> fieldHeadingSupplier,
      DoubleSupplier turretOmegaRadPerSecSupplier,
      Supplier<Rotation2d> chassisHeadingSupplier) {
    Objects.requireNonNull(fieldHeadingSupplier, "fieldHeadingSupplier");
    Objects.requireNonNull(turretOmegaRadPerSecSupplier, "turretOmegaRadPerSecSupplier");
    Objects.requireNonNull(chassisHeadingSupplier, "chassisHeadingSupplier");
    return run(() ->
        setTargetFieldRelative(
            fieldHeadingSupplier.get(),
            chassisHeadingSupplier.get(),
            turretOmegaRadPerSecSupplier.getAsDouble()));
  }

  /**
   * Returns a command that holds {@code degrees} until interrupted.
   *
   * @param degrees target turret angle in degrees
   * @return hold command requiring this subsystem
   */
  public Command holdDegrees(double degrees) {
    return run(() -> setTargetDegrees(degrees));
  }

  /**
   * Returns a command that slews to {@code degrees} and finishes once {@link #isAimed()} holds.
   *
   * @param degrees target turret angle in degrees
   * @return go-to command requiring this subsystem
   */
  public Command goToDegrees(double degrees) {
    return holdDegrees(degrees).until(this::isAimed);
  }

  /**
   * Returns a command that continuously holds the turret centered at {@code 0.0 deg}.
   *
   * @return center-hold command requiring this subsystem
   */
  public Command holdCenter() {
    return holdDegrees(0.0);
  }

  /**
   * Returns a command that drives the turret gently into a hard stop and zeroes its position.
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
    if (dualEncoderTracker != null && dualEncoderTracker.isContinuousVerificationEnabled()) {
      dualEncoderTracker.poll(config.minAngleDegrees(), config.maxAngleDegrees());
    }
  }

  @Override
  protected void logMechanismTelemetry() {
    String prefix = logPrefix();
    Logging.logDouble(prefix + "/AngleDeg", getAngleDegrees(), "deg", Logging.Destination.BOTH);
    Logging.logDouble(prefix + "/TargetDeg", targetDegrees, "deg", Logging.Destination.BOTH);
    Logging.logDouble(
        prefix + "/TargetRateDegPerS", targetRateDegPerSec, "deg/s", Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/Aimed", isAimed(), Logging.Destination.LOG_ONLY);
    Logging.logBoolean(prefix + "/TargetReachable", targetReachable, Logging.Destination.LOG_ONLY);
    if (dualEncoderTracker != null) {
      dualEncoderTracker.logTelemetry(prefix);
    }
  }

  @Override
  public void close() {
    if (dualEncoderTracker != null) {
      dualEncoderTracker.close();
    }
    super.close();
  }

  /** Dispatches Motion Magic for large slews and velocity-FF PositionVoltage for tight tracking. */
  private void dispatchHybridControl(double desiredDeg, double velocityRps) {
    if (!homing.isClosedLoopAllowed()) {
      return;
    }
    double desiredRot = MechanismMath.degreesToRotations(desiredDeg);
    double cableFF = cableFeedForwardVolts();
    if (TurretMath.shouldUseMotionMagic(
        getAngleDegrees(), desiredDeg, config.wrapProfileThresholdDegrees())) {
      wrapping = true;
      io.setMotionMagicPosition(desiredRot, cableFF);
    } else {
      wrapping = false;
      io.setPosition(desiredRot, velocityRps, cableFF);
    }
  }

  /** Clamps {@code degrees} to configured travel limits unless continuous mode is active. */
  private double clampAngle(double degrees) {
    return TurretMath.clampDegrees(
        degrees, config.minAngleDegrees(), config.maxAngleDegrees(), config.continuous());
  }

  /** Computes optional cable-chain spring compensation feedforward at the current turret angle. */
  private double cableFeedForwardVolts() {
    return TurretMath.cableSpringFeedForwardVolts(
        getAngleDegrees(),
        config.cableForwardZoneDegrees,
        config.cableReverseZoneDegrees,
        config.cableSpringVolts);
  }
}
