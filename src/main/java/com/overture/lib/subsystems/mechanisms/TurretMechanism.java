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
 * Ready-to-use rotating turret subsystem for aiming a shooter or camera horizontally (in
 * <em>azimuth</em>) independently of which way the robot chassis is facing.
 *
 * <p>Handles all the tricky turret math automatically:
 *
 * <ul>
 *   <li><strong>Limited overlap wrap-around:</strong> for turrets with wires (like {@code -205 deg}
 *       to {@code +205 deg}), automatically chooses the closest equivalent angle, uses
 *       <em>hysteresis</em> (resistance to switching sides near the boundary) so tiny noise never
 *       makes the turret flip back and forth, and reports {@link #isTargetReachable()} if a turret
 *       with less than 360 deg travel hits an unreachable <em>dead zone</em>.
 *   <li><strong>Continuous 360-degree slip-ring mode:</strong> for turrets that can spin forever,
 *       always takes the shortest path with no stops.
 *   <li><strong>Vernier / Chinese Remainder Theorem (CRT) dual-CANcoder sensing:</strong> pass two
 *       geared absolute CANcoders via {@link DualEncoderConfig} (as used on v1 Shelby and Overture
 *       Katana) to know the exact multi-turn turret angle on boot without homing and detect slipped
 *       gears live during matches.
 *   <li><strong>Hybrid tracking control:</strong> automatically uses smooth <em>Motion Magic</em>
 *       for big 360-degree wrap-arounds ({@code |error| > wrapProfileThresholdDeg}) so the turret
 *       never overshoots, and switches to velocity-feedforward {@code PositionVoltage} once close
 *       to target so it stays locked onto moving targets while the robot drives and spins.
 *   <li><strong>Full OvertureLib wiring:</strong> integrates directly with {@link ShotSolution},
 *       {@link com.overture.lib.energy.EnergyBudget}, {@link Logging}, and SysId.
 * </ul>
 */
public class TurretMechanism extends BaseMechanism {
  /** Read-only configuration bundle for {@link TurretMechanism}, built via {@link #builder}. */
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

    /** Creates an immutable {@link TurretMechanism} configuration. */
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
     * Starts a fluent builder for configuring a {@link TurretMechanism}.
     *
     * @param name unique display name (for example {@code "Turret"}, used for telemetry logs,
     *     alerts, and {@link com.overture.lib.energy.EnergyBudget})
     * @param leaderCanId CAN bus ID of the turret's TalonFX motor
     * @param canBus CAN bus where the turret motor and optional CANcoders are wired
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
     * Returns {@code true} if the turret spins freely forever without stops (slip-ring turret).
     *
     * @return {@code true} for continuous 360-degree mode
     */
    public boolean continuous() {
      return continuous;
    }

    /**
     * Returns the reverse (most negative) soft limit in degrees (ignored when continuous).
     *
     * @return minimum angle in degrees
     */
    public double minAngleDegrees() {
      return minAngleDegrees;
    }

    /**
     * Returns the forward (most positive) soft limit in degrees (ignored when continuous).
     *
     * @return maximum angle in degrees
     */
    public double maxAngleDegrees() {
      return maxAngleDegrees;
    }

    /**
     * Returns the optional boot angle seed in degrees, or {@code NaN} if not explicitly seeded.
     *
     * @return starting angle in degrees, or {@code NaN}
     */
    public double startingAngleDegrees() {
      return startingAngleDegrees;
    }

    /**
     * Returns the <em>hysteresis</em> penalty (in degrees) resisting wrap-branch flips near overlap
     * boundaries.
     *
     * @return wrap hysteresis in degrees
     */
    public double wrapHysteresisDegrees() {
      return wrapHysteresisDegrees;
    }

    /**
     * Returns the angular error threshold (in degrees) above which smooth Motion Magic takes over
     * from direct velocity-feedforward tracking.
     *
     * @return Motion Magic switchover threshold in degrees
     */
    public double wrapProfileThresholdDegrees() {
      return wrapProfileThresholdDegrees;
    }

    /**
     * Returns the target <em>deadband</em> (tiny ignore-zone in degrees) that filters out camera or
     * odometry jitter during tracking.
     *
     * @return target deadband in degrees
     */
    public double targetDeadbandDegrees() {
      return targetDeadbandDegrees;
    }

    /**
     * Returns how close (in degrees) the turret must point to its target for {@link
     * TurretMechanism#isAimed()} to return {@code true}.
     *
     * @return aiming tolerance in degrees
     */
    public double toleranceDegrees() {
      return toleranceDegrees;
    }

    /**
     * Returns the optional Vernier / CRT dual-CANcoder configuration, or {@code null} if unused.
     *
     * @return optional {@link DualEncoderConfig}
     */
    public DualEncoderConfig dualEncoderConfig() {
      return dualEncoderConfig;
    }

    /**
     * Returns the optional hard-stop homing configuration, or {@code null} if unused.
     *
     * @return optional {@link HomingConfig}
     */
    public HomingConfig homingConfig() {
      return homingConfig;
    }

    /**
     * Fluent builder for {@link TurretMechanism.Config}. Inherits shared follower, PID,
     * feedforward, Motion Magic, current-limit, and {@link com.overture.lib.energy.EnergyBudget}
     * methods from {@link MechanismBuilder}.
     */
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

      /** Starts a turret builder defaulting to Brake mode so the barrel holds its aim firmly. */
      private Builder(String name, int leaderCanId, CANBus canBus) {
        super(name, leaderCanId, canBus, NeutralModeValue.Brake, CoastRequest.ALWAYS_BRAKE);
      }

      @Override
      protected Builder self() {
        return this;
      }

      /**
       * Sets the total gear reduction ratio from motor shaft to turret ring (how many full turns
       * the motor spins for 1 full 360-degree rotation of the turret -- for example, {@code 50.0}
       * for a 50:1 reduction).
       *
       * @param gearRatio positive motor-to-turret gear ratio
       * @return this builder
       */
      public Builder gearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
        return this;
      }

      /**
       * Configures a limited turret with TalonFX <em>software limit switches</em> (soft limits) at
       * {@code [minDegrees, maxDegrees]} so wires cannot snap. Supports symmetric <em>overlap</em>
       * turrets (like {@code [-205, +205] deg}, giving 50 deg of overlap behind the robot),
       * asymmetric limits (like v1 Shelby's {@code [-219, +207] deg}), and narrow {@code < 360 deg}
       * turrets with a rear <em>dead zone</em>.
       *
       * @param minDegrees reverse (most negative) soft limit in degrees
       * @param maxDegrees forward (most positive) soft limit in degrees (must exceed {@code
       *     minDegrees})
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
       * Configures an unlimited <em>continuous</em> 360-degree slip-ring turret (turns off software
       * limits and always rotates along the shortest angular path without ever needing to unwrap).
       *
       * @return this builder
       */
      public Builder continuous() {
        this.continuous = true;
        return this;
      }

      /**
       * Tells the turret what angle (in degrees) it physically starts at when the robot turns on
       * (for example, {@code 0.0} pointing straight forward). Ignored when a single or dual
       * absolute CANcoder is configured.
       *
       * @param angleDegrees initial known angle in degrees
       * @return this builder
       */
      public Builder startingAngleDegrees(double angleDegrees) {
        this.startingAngleDegrees = angleDegrees;
        return this;
      }

      /**
       * Sets the wrap-branch <em>hysteresis</em> penalty in degrees (default {@code 12.0 deg}).
       *
       * <p>What is hysteresis? On an overlap turret (like {@code [-205, +205] deg}), pointing
       * behind the robot can be reached from either side (for example, {@code +190 deg} or {@code
       * -170 deg}). Hysteresis makes the turret reluctant to switch sides unless it actually runs
       * out of travel, preventing tiny sensor noise from causing violent back-and-forth flips.
       *
       * @param hysteresisDegrees non-negative extra angle penalty against switching wrap branches
       * @return this builder
       */
      public Builder wrapHysteresisDegrees(double hysteresisDegrees) {
        this.wrapHysteresisDegrees = Math.max(0.0, hysteresisDegrees);
        return this;
      }

      /**
       * Sets the error switchover threshold (in degrees, default {@code 20.0 deg}) for hybrid
       * turret control. When the turret is farther than this from its target (for example, during a
       * big 300-degree wrap-around), it uses smooth <em>Motion Magic</em> so it does not overshoot;
       * once inside this window, it switches to direct velocity-feedforward {@code PositionVoltage}
       * for razor-sharp tracking while the robot drives and spins.
       *
       * @param thresholdDegrees non-negative switchover error threshold in degrees
       * @return this builder
       */
      public Builder wrapProfileThresholdDegrees(double thresholdDegrees) {
        this.wrapProfileThresholdDegrees = Math.max(0.0, thresholdDegrees);
        return this;
      }

      /**
       * Sets the target <em>deadband</em> in degrees (default {@code 0.20 deg}). A deadband is a
       * tiny ignore-zone: if the target moved by less than this amount since the last tick, the
       * turret keeps its current setpoint so tiny camera/odometry noise does not make the motor
       * buzz.
       *
       * @param deadbandDegrees non-negative ignore-zone in degrees
       * @return this builder
       */
      public Builder targetDeadbandDegrees(double deadbandDegrees) {
        this.targetDeadbandDegrees = Math.max(0.0, deadbandDegrees);
        return this;
      }

      /**
       * Sets the aiming <em>tolerance</em> (in degrees, default {@code 3.0 deg}) -- how close the
       * barrel must point to the target before {@link TurretMechanism#isAimed()} returns {@code
       * true} so the indexer knows it is aligned enough to fire.
       *
       * @param toleranceDegrees non-negative aiming tolerance in degrees
       * @return this builder
       */
      public Builder toleranceDegrees(double toleranceDegrees) {
        this.toleranceDegrees = Math.max(0.0, toleranceDegrees);
        return this;
      }

      /**
       * Configures <em>Motion Magic</em> wrap-around cruise speed and acceleration in degrees per
       * second (easier to read than {@link #motionMagic(double, double)}, which uses full rotations
       * per second).
       *
       * @param cruiseDegPerSec top wrap speed in degrees per second
       * @param accelDegPerSec2 ramp-up and slowdown acceleration in degrees per second squared
       * @return this builder
       */
      public Builder motionMagicDegrees(double cruiseDegPerSec, double accelDegPerSec2) {
        return motionMagic(
            MechanismMath.degreesToRotations(cruiseDegPerSec),
            MechanismMath.degreesToRotations(accelDegPerSec2));
      }

      /**
       * Adds optional <em>cable-spring feedforward</em> volts to help push against stiff
       * energy-chain or drag-chain cables whenever the turret twists past its relaxed center zone
       * {@code [reverseZoneDeg, forwardZoneDeg]} (inspired by v1 Shelby).
       *
       * @param forwardZoneDeg positive angle beyond which {@code +springVolts} is added
       * @param reverseZoneDeg negative angle beyond which {@code -springVolts} is added
       * @param springVolts voltage push magnitude in volts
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
       * Attaches a single absolute CANcoder (best for turrets with {@code < 360 deg} travel or a
       * 1:1 sensor shaft; cannot be combined with {@link #dualEncoders}).
       *
       * @param singleEncoder single absolute CANcoder configuration
       * @return this builder
       */
      public Builder singleEncoder(AbsoluteEncoderConfig singleEncoder) {
        this.singleEncoder = singleEncoder;
        return this;
      }

      /**
       * Attaches a <em>Vernier / Chinese Remainder Theorem (CRT)</em> dual-CANcoder pair so a
       * multi-turn turret knows its exact unwrapped angle immediately on boot without homing and
       * alerts the Driver Station if a gear slips (cannot be combined with {@link #singleEncoder}).
       *
       * @param dualEncoders dual-CANcoder gear tooth counts and fault thresholds
       * @return this builder
       */
      public Builder dualEncoders(DualEncoderConfig dualEncoders) {
        this.dualEncoders = dualEncoders;
        return this;
      }

      /**
       * Configures optional <em>hard-stop homing</em> for {@link TurretMechanism#homeCommand()}.
       *
       * @param homingConfig hard-stop homing thresholds and settle time
       * @return this builder
       */
      public Builder homing(HomingConfig homingConfig) {
        this.homingConfig = homingConfig;
        return this;
      }

      /**
       * Validates all settings (including verifying that any dual-encoder CRT gear pair can
       * uniquely cover the turret's travel span) and builds the immutable {@link Config}.
       *
       * @return validated turret configuration
       * @throws IllegalStateException if both single and dual encoders were given, or if the
       *     dual-encoder gear pair repeats before covering the turret's full travel range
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

      /**
       * Ensures single and dual encoders are not both set, and verifies that a dual-encoder gear
       * pair's unique CRT span is at least as wide as a bounded turret's travel span.
       */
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
   * Creates a {@code TurretMechanism} wired to real Phoenix 6 hardware (and automatically reads
   * both absolute CANcoders to seed the turret's true boot angle when {@link DualEncoderConfig} is
   * provided).
   *
   * @param config turret configuration built via {@link Config#builder}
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

  /** Internal test constructor injecting fake motor and dual-encoder IO seams. */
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

  /**
   * Sets the turret's starting angle on boot from (in priority order): dual CRT CANcoders, an
   * explicit {@code startingAngleDegrees}, or whatever angle the motor already reports.
   */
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
   * Commands the turret directly to a specific unwrapped angle (for example, {@code 0.0 deg} to
   * center or {@code +195.0 deg} to test the positive limit) using smooth Motion Magic profiling.
   *
   * @param degrees target unwrapped turret angle in degrees (clamped inside travel limits unless
   *     continuous)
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
   * Aims the turret toward a desired direction relative to the front of the robot, automatically
   * choosing the best wrap branch with overlap <em>hysteresis</em>, filtering tiny jitter with
   * <em>deadband</em>, and selecting Motion Magic or direct position control.
   *
   * @param desiredRobotRelative desired pointing angle relative to the front of the robot
   */
  public void setTargetRobotRelative(Rotation2d desiredRobotRelative) {
    setTargetRobotRelative(desiredRobotRelative, 0.0);
  }

  /**
   * Aims the turret toward a desired robot-relative heading while also feeding forward the expected
   * angular turn speed ({@code velocityRadPerSec}) so the turret stays locked on target even while
   * the robot spins rapidly.
   *
   * @param desiredRobotRelative desired pointing angle relative to the front of the robot
   * @param velocityRadPerSec expected robot-relative turret turn rate in radians/sec (for example,
   *     {@link ShotSolution#turretAimRateRadPerSec()})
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
   * Aims the turret toward a desired <em>field-relative</em> compass direction (such as pointing at
   * the Hub) by subtracting the robot's current chassis heading, then applying wrap-around,
   * hysteresis, and velocity feedforward automatically.
   *
   * @param desiredFieldHeading desired aiming direction on the field
   * @param chassisHeading current direction the robot chassis is facing on the field
   * @param turretVelocityRadPerSec robot-relative turret turn-rate feedforward, in radians/sec
   */
  public void setTargetFieldRelative(
      Rotation2d desiredFieldHeading, Rotation2d chassisHeading, double turretVelocityRadPerSec) {
    Objects.requireNonNull(desiredFieldHeading, "desiredFieldHeading");
    Objects.requireNonNull(chassisHeading, "chassisHeading");
    double relDeg = TurretMath.fieldToRobotRelativeDegrees(desiredFieldHeading, chassisHeading);
    setTargetRobotRelative(Rotation2d.fromDegrees(relDeg), turretVelocityRadPerSec);
  }

  /**
   * Re-reads the configured Vernier / CRT dual-CANcoder pair and copies the solved absolute angle
   * back into the motor sensor (only if both sensors are connected and their <em>residual</em>
   * disagreement is within tolerance). Useful as a pit reset button or recovery action.
   *
   * @return {@code true} if the dual encoders agreed and successfully re-seeded the motor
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
   * Manually tells the turret "you are currently at {@code degrees}" and marks it homed.
   *
   * @param degrees known physical turret angle right now, in degrees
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
   * Returns the turret's current measured angle relative to the front of the robot, in degrees.
   *
   * @return current turret angle in degrees
   */
  public double getAngleDegrees() {
    return MechanismMath.rotationsToDegrees(inputs.positionMechanismUnits);
  }

  /**
   * Returns the turret's current measured angle relative to the front of the robot as a {@link
   * Rotation2d}.
   *
   * @return robot-relative turret angle
   */
  public Rotation2d getAngle() {
    return Rotation2d.fromDegrees(getAngleDegrees());
  }

  /**
   * Returns the compass direction on the field (<em>field-relative</em> heading) that the turret
   * barrel is physically pointing right now, by adding {@code chassisHeading} and the turret angle.
   * Pass this directly to {@link ShotSolution#isWithinMissRadius(Rotation2d, double)}.
   *
   * @param chassisHeading current field-relative heading of the robot chassis
   * @return field-relative direction the turret barrel is aiming
   */
  public Rotation2d getFieldMuzzleHeading(Rotation2d chassisHeading) {
    return TurretMath.robotRelativeToFieldHeading(
        Objects.requireNonNull(chassisHeading, "chassisHeading"), getAngleDegrees());
  }

  /**
   * Returns how fast the turret is currently rotating, in degrees per second.
   *
   * @return measured rotation speed in deg/s
   */
  public double getVelocityDegreesPerSec() {
    return MechanismMath.rpsToDegreesPerSec(inputs.velocityMechanismUnitsPerSec);
  }

  /**
   * Returns the unwrapped angle (in degrees) the turret is currently trying to hold.
   *
   * @return active target angle in degrees
   */
  public double getTargetDegrees() {
    return targetDegrees;
  }

  /**
   * Returns the latest velocity feedforward turn rate sent to the turret, in degrees per second.
   *
   * @return active target turn rate in deg/s
   */
  public double getTargetRateDegreesPerSec() {
    return targetRateDegPerSec;
  }

  /**
   * Returns {@code true} when the turret is homed, the target is physically reachable (not inside a
   * dead zone), and the barrel is pointing within configured aiming tolerance of the target. Use
   * this in your shooting gate before feeding the indexer.
   *
   * @return {@code true} when aimed and ready to shoot
   */
  public boolean isAimed() {
    return homing.isHomed()
        && targetReachable
        && MechanismMath.isWithinTolerance(
            getAngleDegrees(), targetDegrees, config.toleranceDegrees());
  }

  /**
   * Same as {@link #isAimed()} -- provided so all positional mechanisms share the same method name.
   *
   * @return {@code true} when settled on target
   */
  public boolean isAtTarget() {
    return isAimed();
  }

  /**
   * Returns {@code true} when the desired aiming direction is physically reachable by the turret
   * (always {@code true} for continuous 360-degree or {@code >= 360 deg} overlap turrets; becomes
   * {@code false} when a {@code < 360 deg} turret's target falls inside its rear <em>dead
   * zone</em>).
   *
   * @return {@code true} when the latest target is reachable
   */
  public boolean isTargetReachable() {
    return targetReachable;
  }

  /**
   * Returns {@code true} when the turret is currently doing a large smooth Motion Magic wrap-around
   * instead of tight velocity-feedforward tracking.
   *
   * @return {@code true} during large wrap slews
   */
  public boolean isWrapping() {
    return wrapping;
  }

  /**
   * Returns {@code true} while configured dual CRT CANcoders are both connected and agreeing within
   * residual tolerance (always {@code true} if dual encoders are not used). If this turns {@code
   * false}, a gear may have skipped teeth or a CANcoder wire unplugged.
   *
   * @return {@code true} when dual-encoder health checks pass
   */
  public boolean isEncoderHealthy() {
    return dualEncoderTracker == null || dualEncoderTracker.isHealthy();
  }

  /**
   * Returns the most recent Vernier / CRT dual-encoder calculation (angle, residual, and raw
   * encoder readings), or empty if dual encoders are not configured.
   *
   * @return optional latest {@link DualEncoderMath.Solution}
   */
  public Optional<DualEncoderMath.Solution> getLastDualEncoderSolution() {
    return dualEncoderTracker == null ? Optional.empty() : dualEncoderTracker.getLastSolution();
  }

  /**
   * Returns {@code true} if the turret's zero angle is trusted.
   *
   * @return {@code true} if homed
   */
  public boolean isHomed() {
    return homing.isHomed();
  }

  /**
   * Shifts all future aim targets left or right by {@code deltaDegrees} (live <em>trim offset</em>
   * so an operator can nudge left/right aim by 1-2 degrees during a match).
   *
   * @param deltaDegrees incremental trim offset in degrees
   */
  public void addOffsetDegrees(double deltaDegrees) {
    if (Double.isFinite(deltaDegrees)) {
      manualOffsetDegrees += deltaDegrees;
    }
  }

  /** Resets any live operator aim trim offset back to {@code 0.0} degrees. */
  public void clearOffset() {
    manualOffsetDegrees = 0.0;
  }

  /**
   * Returns a command that continuously aims the turret using live shoot-on-the-move {@link
   * ShotSolution} predictions (automatically applying wrap-around, hysteresis, Motion Magic wraps,
   * and turret angular-velocity feedforward while the robot drives and spins). Ideal as the
   * turret's default command so the barrel is always pre-aimed.
   *
   * @param solutionSupplier supplier providing the latest {@link ShotSolution}
   * @param chassisHeadingSupplier supplier providing the robot's current field heading (for
   *     example, {@code () -> chassis.getEstimatedPose().getRotation()})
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
   * Returns a command that continuously aims the turret at any live <em>field-relative</em> heading
   * supplier with optional turn-rate feedforward.
   *
   * @param fieldHeadingSupplier supplier returning the desired field-relative muzzle heading
   * @param turretOmegaRadPerSecSupplier supplier returning robot-relative turn-rate feedforward in
   *     radians/sec (pass {@code () -> 0.0} for stationary targets)
   * @param chassisHeadingSupplier supplier returning the robot's current field heading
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
   * Returns a command that holds the turret at a fixed unwrapped angle until interrupted.
   *
   * @param degrees target turret angle in degrees
   * @return continuous hold command requiring this subsystem
   */
  public Command holdDegrees(double degrees) {
    return run(() -> setTargetDegrees(degrees));
  }

  /**
   * Returns a command that rotates the turret to {@code degrees} and automatically finishes once
   * {@link #isAimed()} becomes {@code true}.
   *
   * @param degrees target turret angle in degrees
   * @return go-to command that finishes on arrival
   */
  public Command goToDegrees(double degrees) {
    return holdDegrees(degrees).until(this::isAimed);
  }

  /**
   * Returns a command that smoothly returns and holds the turret straight forward at {@code 0.0
   * deg} (handy for stowing, climbing, or un-twisting cables).
   *
   * @return center-hold command requiring this subsystem
   */
  public Command holdCenter() {
    return holdDegrees(0.0);
  }

  /**
   * Returns a command that runs <em>hard-stop homing</em>: gently pushes the turret into a physical
   * stop (temporarily ignoring soft limits), waits until contact settles, stops the motor, resets
   * angle to {@code homedPositionUnits}, and marks it homed.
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
