// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.overture.lib.energy.BreakerThermalMath;
import com.overture.lib.energy.PowerDistributionCurrentSource;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.PowerDistribution;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Declarative configuration for {@link SwerveChassis}, built from CAD facts ({@link
 * ChassisProfile}) and per-corner {@link ModuleWiring}.
 *
 * <p>Resolves all per-module Phoenix actuator configurations, CAN bus bindings, and derived {@code
 * Slot0}/{@code Slot1} gains once at build time so hardware actuators and {@link
 * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics} always share one source of truth.
 */
public final class SwerveChassisConfig {
  /**
   * Immutable, vendor-free resolved actuator configuration for a single swerve corner.
   *
   * <p>All Phoenix 6 struct construction happens behind {@link PhoenixSwerveModuleIO} via {@link
   * PhoenixSwerveConfigTranslator}; in-memory and replay adapters read these values directly.
   *
   * @param moduleName corner display name (e.g. {@code "Front Left"})
   * @param canBus CAN bus handle shared by this corner's motors and CANcoder
   * @param driveMotorId CAN ID of the drive TalonFX
   * @param turnMotorId CAN ID of the azimuth TalonFX
   * @param canCoderId CAN ID of the fused CANcoder
   * @param encoderOffsetRotations absolute CANcoder magnet zero offset, in rotations
   * @param driveInverted {@code true} for clockwise-positive drive polarity
   * @param turnInverted {@code true} for clockwise-positive azimuth polarity
   * @param wheelDiameterMeters resolved tire outer diameter, in meters
   * @param driveGearRatio drive motor-to-wheel gear reduction
   * @param turnGearRatio azimuth motor-to-module gear reduction
   * @param couplingGearRatio mechanical drive-to-steer bevel coupling ratio (0 when uncoupled)
   * @param useFOCDrive {@code true} to enable Phoenix Pro FOC on drive
   * @param useFOCTurn {@code true} to enable Phoenix Pro FOC on steer
   * @param driveControlMode configured drive closed-loop control strategy
   * @param useTorqueCurrentControl {@code true} when running torque-current FOC velocity control
   * @param turnDeadbandDegrees idle azimuth deadband, in degrees
   * @param driveStatorCurrentLimitAmps drive stator current limit, in amps
   * @param driveSupplyCurrentLimitAmps drive peak supply current limit, in amps
   * @param driveSupplyCurrentLowerLimitAmps drive sustained lower supply limit, in amps
   * @param turnSupplyCurrentLimitAmps steer supply current limit, in amps
   * @param driveSlot0KP drive Slot 0 voltage proportional gain
   * @param driveSlot0KS drive Slot 0 static friction voltage feedforward
   * @param driveSlot0KV drive Slot 0 velocity voltage feedforward
   * @param driveSlot0KA drive Slot 0 acceleration voltage feedforward
   * @param driveSlot1KP drive Slot 1 torque-current proportional gain
   * @param driveSlot1KS drive Slot 1 static friction torque-current feedforward
   * @param driveSlot1KV drive Slot 1 viscous torque-current feedforward
   * @param turnKP steer Slot 0 proportional gain
   * @param turnKD steer Slot 0 derivative gain
   * @param turnKS steer Slot 0 static friction feedforward
   * @param turnKV steer Slot 0 velocity feedforward
   */
  public record ResolvedModuleConfig(
      String moduleName,
      CANBus canBus,
      int driveMotorId,
      int turnMotorId,
      int canCoderId,
      double encoderOffsetRotations,
      boolean driveInverted,
      boolean turnInverted,
      double wheelDiameterMeters,
      double driveGearRatio,
      double turnGearRatio,
      double couplingGearRatio,
      boolean useFOCDrive,
      boolean useFOCTurn,
      DriveControlMode driveControlMode,
      boolean useTorqueCurrentControl,
      double turnDeadbandDegrees,
      double driveStatorCurrentLimitAmps,
      double driveSupplyCurrentLimitAmps,
      double driveSupplyCurrentLowerLimitAmps,
      double turnSupplyCurrentLimitAmps,
      double driveSlot0KP,
      double driveSlot0KS,
      double driveSlot0KV,
      double driveSlot0KA,
      double driveSlot1KP,
      double driveSlot1KS,
      double driveSlot1KV,
      double turnKP,
      double turnKD,
      double turnKS,
      double turnKV) {}

  /** Package-private bundle of optional Phoenix 6 escape-hatch customizer callbacks. */
  record PhoenixCustomizers(
      Consumer<TalonFXConfiguration> driveMotor,
      Consumer<TalonFXConfiguration> turnMotor,
      Consumer<CanCoderConfig> canCoder) {
    static final PhoenixCustomizers NONE = new PhoenixCustomizers(null, null, null);
  }

  /** Resolved configuration for the front-left swerve module. */
  public final ResolvedModuleConfig frontLeft;

  /** Resolved configuration for the front-right swerve module. */
  public final ResolvedModuleConfig frontRight;

  /** Resolved configuration for the back-left swerve module. */
  public final ResolvedModuleConfig backLeft;

  /** Resolved configuration for the back-right swerve module. */
  public final ResolvedModuleConfig backRight;

  /** CAN bus handle shared by the drivetrain modules and Pigeon 2. */
  public final CANBus canBus;

  /** Name of the drivetrain CAN bus (empty string for default RIO bus). */
  public final String canBusName;

  /**
   * Pre-built {@link OverPigeon} instance if supplied directly, or {@code null} to construct from
   * {@link #pigeonId}.
   */
  public final OverPigeon pigeon;

  /** CAN ID of the Pigeon 2 when {@link #pigeon} is not supplied directly. */
  public final int pigeonId;

  /** Immutable CAD-derived physical drivetrain specification. */
  public final ChassisProfile profile;

  /** Snapshot of the {@link SlipAwarePoseEstimator} configuration. */
  public final SlipAwarePoseEstimator.Config estimatorConfig;

  /**
   * Heading controller used by {@link SwerveChassis#aimAt} and {@link SwerveChassis#aimAtPoint}.
   */
  public final HeadingController headingController;

  /** Tuning parameters used by {@link SwerveChassis#dodge}. */
  public final SwerveDodge.Config dodgeConfig;

  /**
   * Tuning parameters for built-in 100 Hz teleop gyro yaw-rate damping inside {@link SwerveChassis}
   * (defaults to {@link YawRateDampingMath.Config#defaults()}).
   */
  public final YawRateDampingMath.Config yawRateDampingConfig;

  /** Minimum battery voltage target (V) used by the brownout-prevention current budgeter. */
  public final double batteryVoltageFloorV;

  /** Minimum total drivetrain supply-current allowance (A) under heavy voltage sag. */
  public final double minDrivetrainBudgetAmps;

  /** Maximum total drivetrain supply-current allowance (A) on a fresh battery. */
  public final double maxDrivetrainBudgetAmps;

  /** Drive Slot 1 static current (A) cancelled during active braking so wheels stop crisply. */
  public final double brakeDragKSAmps;

  /** Drive Slot 1 viscous current (A per wheel rps) cancelled during active braking. */
  public final double brakeDragKVAmpsPerWheelRps;

  /** Motor temperature warning alert threshold in degrees Celsius (default {@code 80.0 C}). */
  public final double motorTempWarnC;

  /**
   * Main circuit breaker continuous rating used by {@code EnergyBudget} (default {@code 120 A}).
   */
  public final double mainBreakerRatingAmps;

  /**
   * Optional whole-robot total current supplier (e.g. from {@link PowerDistribution}), nullable.
   */
  public final DoubleSupplier totalCurrentSupplier;

  /** Target inner swerve control loop frequency in Hz (default {@code 100.0 Hz}). */
  public final double controlLoopHz;

  /** Package-private optional Phoenix 6 adapter escape-hatch customizers. */
  final PhoenixCustomizers phoenixCustomizers;

  /** Resolves the chassis profile, CAN bus, four corners, and controllers from {@code b}. */
  private SwerveChassisConfig(Builder b) {
    this.profile = b.profileBuilder.build();
    this.canBusName = b.canBusName != null ? b.canBusName : "";
    this.canBus = b.canBus != null ? b.canBus : new CANBus(this.canBusName);
    if (b.pigeon == null && b.pigeonId < 0) {
      throw new IllegalStateException("Either pigeon(OverPigeon) or pigeonId(int) must be set");
    }
    this.pigeon = b.pigeon;
    this.pigeonId = b.pigeonId;
    this.phoenixCustomizers =
        new PhoenixCustomizers(b.driveMotorCustomizer, b.turnMotorCustomizer, b.canCoderCustomizer);

    double derivedKV = this.profile.derivedKVVoltsPerWheelRps();
    double derivedTurnKV = this.profile.derivedTurnKVVoltsPerAzimuthRps();
    double slot1Kp =
        MathUtil.clamp(0.45 * derivedKV / this.profile.driveMotorResistanceOhms(), 12.0, 18.0);
    ResolvedModuleConfig[] resolved = resolveCorners(b, derivedKV, derivedTurnKV, slot1Kp);
    this.frontLeft = resolved[0];
    this.frontRight = resolved[1];
    this.backLeft = resolved[2];
    this.backRight = resolved[3];

    this.brakeDragKSAmps = this.frontLeft.driveSlot1KS();
    this.brakeDragKVAmpsPerWheelRps = this.frontLeft.driveSlot1KV();
    this.estimatorConfig = new SlipAwarePoseEstimator.Config(b.estimatorConfig);
    this.headingController =
        b.headingController != null
            ? b.headingController
            : HeadingController.fromProfile(this.profile);
    this.dodgeConfig = b.dodgeConfig != null ? b.dodgeConfig : new SwerveDodge.Config();
    this.yawRateDampingConfig =
        b.yawRateDampingConfig != null
            ? b.yawRateDampingConfig
            : YawRateDampingMath.Config.defaults();
    this.batteryVoltageFloorV = b.batteryVoltageFloorV;
    this.minDrivetrainBudgetAmps = b.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = b.maxDrivetrainBudgetAmps;
    this.motorTempWarnC = b.motorTempWarnC;
    this.mainBreakerRatingAmps = b.mainBreakerRatingAmps;
    this.totalCurrentSupplier = b.totalCurrentSupplier;
    this.controlLoopHz = b.controlLoopHz;
  }

  /** Resolves all four immutable vendor-free swerve corner configurations. */
  private ResolvedModuleConfig[] resolveCorners(
      Builder b, double derivedKV, double derivedTurnKV, double slot1Kp) {
    return new ResolvedModuleConfig[] {
      resolveCorner(b, b.frontLeftWiring, derivedKV, derivedTurnKV, slot1Kp),
      resolveCorner(b, b.frontRightWiring, derivedKV, derivedTurnKV, slot1Kp),
      resolveCorner(b, b.backLeftWiring, derivedKV, derivedTurnKV, slot1Kp),
      resolveCorner(b, b.backRightWiring, derivedKV, derivedTurnKV, slot1Kp)
    };
  }

  /** Private resolved drive-mode and feedforward gains passed into corner assembly. */
  private record ResolvedGains(
      DriveControlMode mode,
      boolean useTorqueCurrent,
      double slot0KV,
      double slot1KP,
      double turnKV) {}

  /** Resolves one swerve corner into an immutable {@link ResolvedModuleConfig}. */
  private ResolvedModuleConfig resolveCorner(
      Builder b, ModuleWiring w, double derivedKV, double derivedTurnKV, double slot1Kp) {
    Objects.requireNonNull(w, "All four swerve modules must be configured via modules(...)");
    DriveControlMode mode = resolveControlMode(b);
    boolean useTorqueCurrent =
        mode == DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC
            || (mode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC && b.useFOCDrive);
    double s0kV = Double.isFinite(b.driveSlot0KV) ? b.driveSlot0KV : derivedKV;
    double s1kP = Double.isFinite(b.driveSlot1KP) ? b.driveSlot1KP : slot1Kp;
    return assembleModuleConfig(
        b, w, new ResolvedGains(mode, useTorqueCurrent, s0kV, s1kP, derivedTurnKV));
  }

  /** Assembles an immutable {@link ResolvedModuleConfig} from resolved corner inputs. */
  private ResolvedModuleConfig assembleModuleConfig(Builder b, ModuleWiring w, ResolvedGains g) {
    return new ResolvedModuleConfig(
        w.name(),
        this.canBus,
        w.driveMotorId(),
        w.turnMotorId(),
        w.canCoderId(),
        w.encoderOffsetRotations(),
        w.driveInverted(),
        w.turnInverted(),
        this.profile.wheelRadiusMeters() * 2.0,
        this.profile.driveGearRatio(),
        this.profile.turnGearRatio(),
        b.couplingGearRatio,
        b.useFOCDrive,
        b.useFOCTurn,
        g.mode(),
        g.useTorqueCurrent(),
        b.turnDeadbandDegrees,
        this.profile.statorCurrentLimitAmps(),
        this.profile.supplyCurrentLimitAmps(),
        b.supplyCurrentLowerLimitAmps,
        b.turnSupplyCurrentLimitAmps,
        b.driveSlot0KP,
        b.driveSlot0KS,
        g.slot0KV(),
        b.driveSlot0KA,
        g.slot1KP(),
        b.driveSlot1KS,
        b.driveSlot1KV,
        b.turnKP,
        b.turnKD,
        b.turnKS,
        g.turnKV());
  }

  /** Returns configured drive control mode, defaulting to torque-current FOC preference. */
  private static DriveControlMode resolveControlMode(Builder b) {
    return b.driveControlMode != null
        ? b.driveControlMode
        : DriveControlMode.PREFER_TORQUE_CURRENT_FOC;
  }

  /** Package-private factory creating {@link DrivetrainDynamics} from this config and wheels. */
  DrivetrainDynamics createDynamics(
      SwerveDriveKinematics kinematics, SwerveModuleState[] initialStates) {
    Rotation2d[] initAngles = {
      initialStates[0].angle, initialStates[1].angle, initialStates[2].angle, initialStates[3].angle
    };
    return new DrivetrainDynamics(
        this.profile,
        kinematics,
        this.batteryVoltageFloorV,
        this.minDrivetrainBudgetAmps,
        this.maxDrivetrainBudgetAmps,
        this.brakeDragKSAmps,
        this.brakeDragKVAmpsPerWheelRps,
        initAngles);
  }

  /**
   * Returns all four resolved module configurations in standard order (FL, FR, BL, BR). Use this
   * when iterating over module configs in diagnostics or tests.
   *
   * @return 4-element array of resolved module configs
   */
  public ResolvedModuleConfig[] modules() {
    return new ResolvedModuleConfig[] {frontLeft, frontRight, backLeft, backRight};
  }

  /**
   * Starts a fluent builder for {@link SwerveChassisConfig}. Call this inside your robot's {@code
   * Chassis} constructor to describe your drivetrain from CAD facts and per-corner {@link
   * ModuleWiring}.
   *
   * @return new config builder
   */
  public static Builder builder() {
    return new Builder();
  }

  /**
   * Fluent builder for {@link SwerveChassisConfig}. Set CAN bus, Pigeon, geometry, drivetrain
   * ratios, mass/COM, current limits, and the four {@link ModuleWiring} entries, then call {@link
   * #build()}.
   */
  public static final class Builder {
    /** Creates a new builder initialized with sensible swerve defaults. */
    public Builder() {}

    CANBus canBus;
    String canBusName;
    OverPigeon pigeon;
    int pigeonId = -1;
    ModuleWiring frontLeftWiring;
    ModuleWiring frontRightWiring;
    ModuleWiring backLeftWiring;
    ModuleWiring backRightWiring;
    DriveControlMode driveControlMode;
    boolean useFOCDrive = true;
    boolean useFOCTurn = true;
    double supplyCurrentLowerLimitAmps = 40.0;
    double turnSupplyCurrentLimitAmps = 40.0;
    double turnKP = 75.0;
    double turnKD = 0.40;
    double turnKS = 0.15;
    double turnDeadbandDegrees = 0.5;
    double driveSlot0KP = 0.5;
    double driveSlot0KS = 0.2;
    double driveSlot0KV = Double.NaN;
    double driveSlot0KA = 0.0;
    double driveSlot1KP = Double.NaN;
    double driveSlot1KS = 1.5;
    double driveSlot1KV = 0.35;
    Consumer<TalonFXConfiguration> driveMotorCustomizer;
    Consumer<TalonFXConfiguration> turnMotorCustomizer;
    Consumer<CanCoderConfig> canCoderCustomizer;
    final ChassisProfile.Builder profileBuilder = ChassisProfile.builder();
    SlipAwarePoseEstimator.Config estimatorConfig = new SlipAwarePoseEstimator.Config();
    HeadingController headingController;
    SwerveDodge.Config dodgeConfig;
    YawRateDampingMath.Config yawRateDampingConfig = YawRateDampingMath.Config.defaults();
    double batteryVoltageFloorV = 9.4;
    double minDrivetrainBudgetAmps = 55.0;
    double maxDrivetrainBudgetAmps = 115.0;
    double motorTempWarnC = 80.0;
    double couplingGearRatio = 0.0;
    double mainBreakerRatingAmps = BreakerThermalMath.kDefaultRatingAmps;
    DoubleSupplier totalCurrentSupplier;
    double controlLoopHz = ChassisControlLoop.kDefaultHighRateHz;

    /**
     * Sets the drivetrain CAN bus by name (e.g. {@code "OverCANivore"} or {@code "rio"}). Use this
     * in {@code Chassis} setup when all swerve devices and the Pigeon 2 live on one CAN bus.
     *
     * @param name CAN bus name configured in Phoenix Tuner X
     * @return this builder for chaining
     */
    public Builder canBus(String name) {
      this.canBusName = Objects.requireNonNull(name, "name");
      this.canBus = null;
      return this;
    }

    /**
     * Sets the drivetrain CAN bus using an existing {@link CANBus} instance. Use this when sharing
     * a pre-constructed {@code CANBus} object across subsystems.
     *
     * @param bus CAN bus instance
     * @return this builder for chaining
     */
    public Builder canBus(CANBus bus) {
      this.canBus = Objects.requireNonNull(bus, "bus");
      this.canBusName = bus.getName();
      return this;
    }

    /**
     * Supplies a pre-constructed {@link OverPigeon} instead of letting the chassis create one from
     * {@link #pigeonId(int)}. Use this when you need custom {@code Pigeon2Configuration} applied in
     * code or need to share the {@code OverPigeon} reference with another subsystem.
     *
     * @param pigeon existing Pigeon 2 wrapper
     * @return this builder for chaining
     */
    public Builder pigeon(OverPigeon pigeon) {
      this.pigeon = Objects.requireNonNull(pigeon, "pigeon");
      return this;
    }

    /**
     * Sets the CAN ID of the Pigeon 2 so {@link SwerveChassis} constructs it automatically on the
     * configured CAN bus. Use this for the standard setup where mount pose is stored on the Pigeon.
     *
     * @param id Pigeon 2 CAN device ID
     * @return this builder for chaining
     */
    public Builder pigeonId(int id) {
      this.pigeonId = id;
      return this;
    }

    /**
     * Sets symmetric rectangular module placement from wheelbase (front-to-back axle distance) and
     * trackwidth (left-to-right wheel distance). Use this for standard rectangular swerve frames;
     * for asymmetric frames, use {@link #moduleLocations(Translation2d...)}.
     *
     * @param wheelbaseMeters front-to-back distance between module centers, in meters
     * @param trackwidthMeters left-to-right distance between module centers, in meters
     * @return this builder for chaining
     */
    public Builder moduleGeometryMeters(double wheelbaseMeters, double trackwidthMeters) {
      double hx = wheelbaseMeters * 0.5;
      double hy = trackwidthMeters * 0.5;
      profileBuilder.moduleLocations(
          new Translation2d(hx, hy),
          new Translation2d(hx, -hy),
          new Translation2d(-hx, hy),
          new Translation2d(-hx, -hy));
      return this;
    }

    /**
     * Sets explicit robot-frame coordinates for all four swerve modules (FL, FR, BL, BR). Use this
     * when the drivetrain has an asymmetric module layout or non-centered origin.
     *
     * @param locations four module positions in robot coordinates (+X forward, +Y left), in meters
     * @return this builder for chaining
     */
    public Builder moduleLocations(Translation2d... locations) {
      profileBuilder.moduleLocations(locations);
      return this;
    }

    /**
     * Sets the drive motor model, gear ratios, and wheel diameter (keeping the default turn motor).
     * Use this when configuring drivetrain CAD specs if your steer motor is the default Kraken X44.
     *
     * @param driveMotor WPILib {@link DCMotor} model for one drive motor (e.g. {@code
     *     DCMotor.getKrakenX60Foc(1)})
     * @param driveGearRatio drive motor-to-wheel reduction (rotations per wheel rotation)
     * @param turnGearRatio steer motor-to-azimuth reduction (rotations per module rotation)
     * @param wheelDiameterMeters measured tire outer diameter, in meters
     * @return this builder for chaining
     */
    public Builder drivetrain(
        DCMotor driveMotor,
        double driveGearRatio,
        double turnGearRatio,
        double wheelDiameterMeters) {
      profileBuilder
          .driveMotor(driveMotor)
          .driveGearRatio(driveGearRatio)
          .turnGearRatio(turnGearRatio)
          .wheelDiameterMeters(wheelDiameterMeters);
      return this;
    }

    /**
     * Sets both drive and turn motor models, gear ratios, and wheel diameter from CAD specs. Use
     * this as the standard way to declare your swerve module hardware so free speed, feedforward
     * {@code kV}, and steer dynamics are derived automatically.
     *
     * @param driveMotor WPILib {@link DCMotor} model for one drive motor
     * @param turnMotor WPILib {@link DCMotor} model for one steer motor
     * @param driveGearRatio drive motor-to-wheel reduction
     * @param turnGearRatio steer motor-to-azimuth reduction
     * @param wheelDiameterMeters measured tire outer diameter, in meters
     * @return this builder for chaining
     */
    public Builder drivetrain(
        DCMotor driveMotor,
        DCMotor turnMotor,
        double driveGearRatio,
        double turnGearRatio,
        double wheelDiameterMeters) {
      profileBuilder.turnMotor(turnMotor);
      return drivetrain(driveMotor, driveGearRatio, turnGearRatio, wheelDiameterMeters);
    }

    /**
     * Overrides the steer motor {@link DCMotor} model independently. Use this if you called the
     * 4-argument {@link #drivetrain(DCMotor, double, double, double)} overload and need a different
     * azimuth motor model.
     *
     * @param turnMotor WPILib {@link DCMotor} model for one steer motor
     * @return this builder for chaining
     */
    public Builder turnMotor(DCMotor turnMotor) {
      profileBuilder.turnMotor(turnMotor);
      return this;
    }

    /**
     * Registers the per-corner physical wiring (names, CAN IDs, CANcoder zero offsets, and
     * inversions) for all four swerve modules. Required before calling {@link #build()}.
     *
     * @param frontLeft front-left module wiring
     * @param frontRight front-right module wiring
     * @param backLeft back-left module wiring
     * @param backRight back-right module wiring
     * @return this builder for chaining
     */
    public Builder modules(
        ModuleWiring frontLeft,
        ModuleWiring frontRight,
        ModuleWiring backLeft,
        ModuleWiring backRight) {
      this.frontLeftWiring = Objects.requireNonNull(frontLeft, "frontLeft");
      this.frontRightWiring = Objects.requireNonNull(frontRight, "frontRight");
      this.backLeftWiring = Objects.requireNonNull(backLeft, "backLeft");
      this.backRightWiring = Objects.requireNonNull(backRight, "backRight");
      return this;
    }

    /**
     * Enables or disables Phoenix Pro Field-Oriented Control (FOC) on drive and steer motors (both
     * default to {@code true}). Disable on unlicensed TalonFX devices that do not have Phoenix Pro.
     *
     * @param drive {@code true} to enable FOC on drive motors
     * @param turn {@code true} to enable FOC on steer motors
     * @return this builder for chaining
     */
    public Builder useFOC(boolean drive, boolean turn) {
      this.useFOCDrive = drive;
      this.useFOCTurn = turn;
      return this;
    }

    /**
     * Overrides the azimuth (steer) motor closed-loop {@code Slot0} PID and static friction gains.
     * Use this if your steer modules oscillate or feel sluggish with the defaults ({@code kP = 75,
     * kD = 0.40, kS = 0.15}).
     *
     * @param kP proportional gain (volts per rotation error)
     * @param kD derivative gain (volts per rps error)
     * @param kS static friction feedforward (volts)
     * @return this builder for chaining
     */
    public Builder turnPid(double kP, double kD, double kS) {
      this.turnKP = kP;
      this.turnKD = kD;
      this.turnKS = kS;
      return this;
    }

    /**
     * Overrides the drive motor voltage-velocity ({@code Slot0}) feedback and feedforward gains.
     * Pass {@link Double#NaN} for {@code kV} to keep the CAD-derived velocity feedforward.
     *
     * @param kP proportional gain (volts per wheel rps error)
     * @param kS static friction feedforward (volts)
     * @param kV velocity feedforward (volts per wheel rps, or {@code NaN} for CAD-derived)
     * @param kA acceleration feedforward (volts per wheel rps^2)
     * @return this builder for chaining
     */
    public Builder driveSlot0(double kP, double kS, double kV, double kA) {
      this.driveSlot0KP = kP;
      this.driveSlot0KS = kS;
      this.driveSlot0KV = kV;
      this.driveSlot0KA = kA;
      return this;
    }

    /**
     * Overrides the drive motor torque-current FOC ({@code Slot1}) gains and active braking drag
     * parameters. Pass {@link Double#NaN} for {@code kP} to keep the CAD-derived gain.
     *
     * @param kP proportional gain (amps per wheel rps error, or {@code NaN} for CAD-derived)
     * @param kS static friction torque-current feedforward (amps)
     * @param kV viscous torque-current feedforward (amps per wheel rps)
     * @return this builder for chaining
     */
    public Builder driveSlot1(double kP, double kS, double kV) {
      this.driveSlot1KP = kP;
      this.driveSlot1KS = kS;
      this.driveSlot1KV = kV;
      return this;
    }

    /**
     * Sets the azimuth angle deadband (default {@code 0.5 deg}) below which idle wheels drop to 0
     * V. Raise slightly if stationary modules hum or buzz on carpet; lower if tighter resting
     * alignment is needed.
     *
     * @param deadbandDegrees angle tolerance in degrees
     * @return this builder for chaining
     */
    public Builder turnDeadbandDegrees(double deadbandDegrees) {
      this.turnDeadbandDegrees = Math.max(0.0, deadbandDegrees);
      return this;
    }

    /**
     * Sets the sustained lower supply-current limit (default {@code 40 A} after {@code 0.5 s}) for
     * each drive motor. Use this to tune breaker protection during long pushing matches.
     *
     * @param lowerLimitAmps sustained supply current limit per drive motor, in amps
     * @return this builder for chaining
     */
    public Builder supplyCurrentLowerLimitAmps(double lowerLimitAmps) {
      this.supplyCurrentLowerLimitAmps = lowerLimitAmps;
      return this;
    }

    /**
     * Sets the peak supply-current limit (default {@code 40 A}) for each steer motor. Lower this if
     * steer motors are on smaller PDH breakers.
     *
     * @param limitAmps supply current limit per steer motor, in amps
     * @return this builder for chaining
     */
    public Builder turnSupplyCurrentLimitAmps(double limitAmps) {
      this.turnSupplyCurrentLimitAmps = limitAmps;
      return this;
    }

    /**
     * Registers a hook to customize every drive motor's {@link TalonFXConfiguration} after default
     * gains and limits are populated. Use this for robot-specific tweaks such as SysId-measured
     * {@code Slot0}/{@code Slot1} gains or custom ramp rates.
     *
     * @param customizer callback mutating each corner's drive config before applying
     * @return this builder for chaining
     */
    public Builder configureDriveMotor(Consumer<TalonFXConfiguration> customizer) {
      this.driveMotorCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    /**
     * Registers a hook to customize every turn motor's {@link TalonFXConfiguration} after defaults
     * are populated. Use this if you need custom azimuth limits, closed-loop ramps, or feedback
     * settings.
     *
     * @param customizer callback mutating each corner's turn config before applying
     * @return this builder for chaining
     */
    public Builder configureTurnMotor(Consumer<TalonFXConfiguration> customizer) {
      this.turnMotorCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    /**
     * Registers a hook to customize every corner's {@link CanCoderConfig} after ID and offset are
     * populated. Use this if your module hardware requires inverted CANcoder direction or a custom
     * discontinuity point.
     *
     * @param customizer callback mutating each corner's CANcoder config before applying
     * @return this builder for chaining
     */
    public Builder configureCanCoder(Consumer<CanCoderConfig> customizer) {
      this.canCoderCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    /**
     * Sets total robot mass including battery and bumpers, in kilograms. Set this accurately from
     * scale or CAD so weight-transfer, anti-tip, and force feedforward calculations match the real
     * robot.
     *
     * @param massKg total robot mass in kilograms
     * @return this builder for chaining
     */
    public Builder massKg(double massKg) {
      profileBuilder.massKg(massKg);
      return this;
    }

    /**
     * Sets the robot's rotational moment of inertia about the vertical Z axis, in {@code kg*m^2}.
     * Optional: if omitted, {@link ChassisProfile} estimates it automatically from mass and module
     * footprint; set explicitly when CAD MOI is known for sharper rotational feedforward.
     *
     * @param moiKgM2 moment of inertia about Z, in {@code kg*m^2}
     * @return this builder for chaining
     */
    public Builder moiKgM2(double moiKgM2) {
      profileBuilder.moiKgM2(moiKgM2);
      return this;
    }

    /**
     * Sets a fixed 3D center of mass in robot coordinates (+X forward, +Y left, +Z up from floor).
     * Set this from CAD so anti-tip protection and corner weight transfer account for heavy or tall
     * superstructures.
     *
     * @param fixedCom center of mass in meters
     * @return this builder for chaining
     */
    public Builder centerOfMass(Translation3d fixedCom) {
      profileBuilder.centerOfMass(fixedCom);
      return this;
    }

    /**
     * Sets a dynamic 3D center of mass supplier queried every loop. Use this on robots with tall
     * elevators or heavy arms so anti-tip limits automatically tighten when the elevator is raised
     * and relax when stowed.
     *
     * @param comSupplier supplier returning live center of mass in robot meters
     * @return this builder for chaining
     */
    public Builder centerOfMass(Supplier<Translation3d> comSupplier) {
      profileBuilder.centerOfMass(comSupplier);
      return this;
    }

    /**
     * Sets drive motor stator (torque/slip) and supply (battery/breaker) current limits in amps.
     * Set these to match your robot's breaker sizing and desired punchiness.
     *
     * @param statorLimitAmps per-motor drive stator current limit, in amps
     * @param supplyLimitAmps per-motor drive supply current limit, in amps
     * @return this builder for chaining
     */
    public Builder currentLimitsAmps(double statorLimitAmps, double supplyLimitAmps) {
      profileBuilder
          .statorCurrentLimitAmps(statorLimitAmps)
          .supplyCurrentLimitAmps(supplyLimitAmps);
      return this;
    }

    /**
     * Overrides the drive motor closed-loop strategy (defaults to {@link
     * DriveControlMode#PREFER_TORQUE_CURRENT_FOC}). Use this if you want to force {@link
     * DriveControlMode#VELOCITY_VOLTAGE} for comparison or testing.
     *
     * @param mode drive closed-loop control strategy
     * @return this builder for chaining
     */
    public Builder driveControlMode(DriveControlMode mode) {
      this.driveControlMode = Objects.requireNonNull(mode, "mode");
      return this;
    }

    /**
     * Tunes the brownout-prevention battery voltage floor and total drivetrain supply-current
     * envelope (defaults: {@code 9.4 V}, {@code 55 A} min, {@code 115 A} max). Raise the floor or
     * lower the max budget on robots with power-hungry shooters or climbers to prevent brownouts.
     *
     * @param voltageFloorV target minimum battery voltage in volts
     * @param minBudgetA minimum total drivetrain supply-current allowance in amps
     * @param maxBudgetA maximum total drivetrain supply-current allowance in amps
     * @return this builder for chaining
     */
    public Builder batteryBudget(double voltageFloorV, double minBudgetA, double maxBudgetA) {
      this.batteryVoltageFloorV = voltageFloorV;
      this.minDrivetrainBudgetAmps = minBudgetA;
      this.maxDrivetrainBudgetAmps = maxBudgetA;
      return this;
    }

    /**
     * Supplies custom {@link SlipAwarePoseEstimator.Config} settings (copied by value). Use this
     * when tuning vision noise, outlier gates, or slip thresholds away from the defaults.
     *
     * @param config pose estimator configuration
     * @return this builder for chaining
     */
    public Builder estimatorConfig(SlipAwarePoseEstimator.Config config) {
      this.estimatorConfig = Objects.requireNonNull(config, "config");
      return this;
    }

    /**
     * Overrides the default physics-derived {@link HeadingController}. Rarely needed; use only if
     * you want custom heading controller gains instead of the automatic CAD-derived controller.
     *
     * @param controller custom heading controller
     * @return this builder for chaining
     */
    public Builder headingController(HeadingController controller) {
      this.headingController = Objects.requireNonNull(controller, "controller");
      return this;
    }

    /**
     * Supplies custom {@link SwerveDodge.Config} defaults used by {@code chassis.dodge(...)}. Use
     * this if you want different default dodge width, flick sensitivity, or forward speed fraction
     * before dashboard tuning.
     *
     * @param config dodge configuration
     * @return this builder for chaining
     */
    public Builder dodgeConfig(SwerveDodge.Config config) {
      this.dodgeConfig = Objects.requireNonNull(config, "config");
      return this;
    }

    /**
     * Configures the built-in 100 Hz teleop gyro yaw-rate damper (enabled by default with {@link
     * YawRateDampingMath.Config#defaults()}). Pass custom gains/filter constants to tune response
     * or {@link YawRateDampingMath.Config#disabled()} to turn it off.
     *
     * @param config yaw-rate damping configuration
     * @return this builder for chaining
     */
    public Builder yawRateDamping(YawRateDampingMath.Config config) {
      this.yawRateDampingConfig = Objects.requireNonNull(config, "config");
      return this;
    }

    /**
     * Disables the built-in teleop gyro yaw-rate damper. Useful during initial robot commissioning
     * before verifying Pigeon 2 yaw sign polarity.
     *
     * @return this builder for chaining
     */
    public Builder disableYawRateDamping() {
      this.yawRateDampingConfig = YawRateDampingMath.Config.disabled();
      return this;
    }

    /**
     * Sets the temperature threshold above which swerve drive and turn motors raise a Driver
     * Station overheat warning alert. Use this to alert pit crew early during back-to-back playoff
     * matches; defaults to {@code 80.0 C}.
     *
     * @param warnTempCelsius warning threshold in degrees Celsius (must be positive and finite)
     * @return this builder for chaining
     */
    public Builder motorTempWarnC(double warnTempCelsius) {
      if (!Double.isFinite(warnTempCelsius) || warnTempCelsius <= 0.0) {
        throw new IllegalArgumentException("motorTempWarnC must be finite and > 0");
      }
      this.motorTempWarnC = warnTempCelsius;
      return this;
    }

    /**
     * Sets the mechanical drive-to-steer bevel coupling ratio (drive rotor rotations induced per
     * full azimuth rotation, matching Phoenix Tuner X's {@code kCoupleRatio}). Use this on coaxial
     * swerve modules (such as SDS MK4i/MK4n/MK5n) so rapid steering is compensated both in sensing
     * (removing phantom travel from odometry and slip residuals) and in closed-loop drive velocity
     * commands (preventing bevel-coupled wheel shimmy and steering drag); defaults to {@code 0.0}
     * (uncoupled).
     *
     * @param ratio drive rotor rotations per azimuth rotation (finite; may be positive, negative,
     *     or {@code 0.0})
     * @return this builder for chaining
     */
    public Builder couplingGearRatio(double ratio) {
      if (!Double.isFinite(ratio)) {
        throw new IllegalArgumentException("couplingGearRatio must be finite");
      }
      this.couplingGearRatio = ratio;
      return this;
    }

    /**
     * Sets the continuous current rating of the main circuit breaker modeled by {@link
     * com.overture.lib.energy.EnergyBudget}. Defaults to {@code 120.0 A}; use this only if testing
     * a non-standard breaker rating.
     *
     * @param ratingAmps breaker rating in amps (must be positive and finite)
     * @return this builder for chaining
     */
    public Builder mainBreakerRatingAmps(double ratingAmps) {
      if (!Double.isFinite(ratingAmps) || ratingAmps <= 0.0) {
        throw new IllegalArgumentException("mainBreakerRatingAmps must be finite and > 0");
      }
      this.mainBreakerRatingAmps = ratingAmps;
      return this;
    }

    /**
     * Connects a WPILib {@link PowerDistribution} (PDH or PDP) so {@link
     * com.overture.lib.energy.EnergyBudget} measures whole-robot total current directly. Use this
     * in {@code Chassis} setup when your robot constructs a {@code PowerDistribution} object.
     *
     * @param powerDistribution robot PDH or PDP instance
     * @return this builder for chaining
     */
    public Builder powerDistribution(PowerDistribution powerDistribution) {
      this.totalCurrentSupplier = new PowerDistributionCurrentSource(powerDistribution);
      return this;
    }

    /**
     * Connects a custom whole-robot total current supplier (in amps) to {@link
     * com.overture.lib.energy.EnergyBudget}. Use this in tests or custom power setups instead of
     * {@link #powerDistribution(PowerDistribution)}.
     *
     * @param supplier supplier returning total robot current draw in amps (or {@code NaN})
     * @return this builder for chaining
     */
    public Builder totalCurrentSupplier(DoubleSupplier supplier) {
      this.totalCurrentSupplier = Objects.requireNonNull(supplier, "supplier");
      return this;
    }

    /**
     * Sets the target frequency of the inner swerve control {@link edu.wpi.first.wpilibj.Notifier}
     * loop (default {@code 100.0 Hz}, clamped to {@code [50.0, 250.0] Hz}). Setting {@code 50.0}
     * runs control synchronously with the 50 Hz command scheduler only.
     *
     * @param hz target inner control loop frequency, in Hz
     * @return this builder for chaining
     */
    public Builder controlLoopHz(double hz) {
      if (!Double.isFinite(hz) || hz < 50.0 || hz > 250.0) {
        throw new IllegalArgumentException("controlLoopHz must be finite and in [50, 250]");
      }
      this.controlLoopHz = hz;
      return this;
    }

    /**
     * Validates all required fields and constructs the immutable {@link SwerveChassisConfig}. Call
     * at the end of the builder chain inside your {@code Chassis} constructor.
     *
     * @return finalized chassis configuration
     * @throws IllegalStateException if neither {@link #pigeon} nor {@link #pigeonId} was set
     * @throws NullPointerException if {@link #modules} was not called
     */
    public SwerveChassisConfig build() {
      return new SwerveChassisConfig(this);
    }
  }
}
