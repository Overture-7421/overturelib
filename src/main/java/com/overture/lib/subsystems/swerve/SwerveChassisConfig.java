// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Declarative configuration for {@link SwerveChassis}, built from CAD facts ({@link
 * ChassisProfile}) and per-corner {@link ModuleWiring}.
 *
 * <p>Resolves all per-module Phoenix actuator configurations, CAN bus bindings, and derived
 * {@code Slot0}/{@code Slot1} gains once at build time so hardware actuators and {@link
 * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics} always share one source of truth.
 */
public final class SwerveChassisConfig {
  /** Immutable, fully resolved actuator configuration for a single swerve corner. */
  public static final class ResolvedModuleConfig {
    private final String moduleName;
    private final CANBus canBus;
    private final int driveMotorId;
    private final int turnMotorId;
    private final double wheelDiameterMeters;
    private final double driveGearRatio;
    private final double turnGearRatio;
    private final boolean useFOCDrive;
    private final boolean useFOCTurn;
    private final DriveControlMode driveControlMode;
    private final boolean useTorqueCurrentControl;
    private final double turnDeadbandDegrees;
    private final TalonFXConfiguration driveMotorConfig;
    private final TalonFXConfiguration turnMotorConfig;
    private final CanCoderConfig encoderConfig;

    private ResolvedModuleConfig(
        String moduleName,
        CANBus canBus,
        int driveMotorId,
        int turnMotorId,
        double wheelDiameterMeters,
        double driveGearRatio,
        double turnGearRatio,
        boolean useFOCDrive,
        boolean useFOCTurn,
        DriveControlMode driveControlMode,
        boolean useTorqueCurrentControl,
        double turnDeadbandDegrees,
        TalonFXConfiguration driveMotorConfig,
        TalonFXConfiguration turnMotorConfig,
        CanCoderConfig encoderConfig) {
      this.moduleName = moduleName;
      this.canBus = canBus;
      this.driveMotorId = driveMotorId;
      this.turnMotorId = turnMotorId;
      this.wheelDiameterMeters = wheelDiameterMeters;
      this.driveGearRatio = driveGearRatio;
      this.turnGearRatio = turnGearRatio;
      this.useFOCDrive = useFOCDrive;
      this.useFOCTurn = useFOCTurn;
      this.driveControlMode = driveControlMode;
      this.useTorqueCurrentControl = useTorqueCurrentControl;
      this.turnDeadbandDegrees = turnDeadbandDegrees;
      this.driveMotorConfig = driveMotorConfig;
      this.turnMotorConfig = turnMotorConfig;
      this.encoderConfig = encoderConfig;
    }

    public String moduleName() {
      return moduleName;
    }

    public CANBus canBus() {
      return canBus;
    }

    public int driveMotorId() {
      return driveMotorId;
    }

    public int turnMotorId() {
      return turnMotorId;
    }

    public double wheelDiameterMeters() {
      return wheelDiameterMeters;
    }

    public double driveGearRatio() {
      return driveGearRatio;
    }

    public double turnGearRatio() {
      return turnGearRatio;
    }

    public boolean useFOCDrive() {
      return useFOCDrive;
    }

    public boolean useFOCTurn() {
      return useFOCTurn;
    }

    public DriveControlMode driveControlMode() {
      return driveControlMode;
    }

    public boolean useTorqueCurrentControl() {
      return useTorqueCurrentControl;
    }

    public double turnDeadbandDegrees() {
      return turnDeadbandDegrees;
    }

    /** Returns a defensive copy of the resolved drive motor configuration. */
    public TalonFXConfiguration driveMotorConfig() {
      return driveMotorConfig.clone();
    }

    /** Returns a defensive copy of the resolved turn motor configuration. */
    public TalonFXConfiguration turnMotorConfig() {
      return turnMotorConfig.clone();
    }

    /** Returns a defensive copy of the resolved absolute encoder configuration. */
    public CanCoderConfig encoderConfig() {
      return new CanCoderConfig(encoderConfig);
    }

    TalonFXConfiguration driveMotorConfigInternal() {
      return driveMotorConfig;
    }

    TalonFXConfiguration turnMotorConfigInternal() {
      return turnMotorConfig;
    }

    CanCoderConfig encoderConfigInternal() {
      return encoderConfig;
    }
  }

  public final ResolvedModuleConfig frontLeft;
  public final ResolvedModuleConfig frontRight;
  public final ResolvedModuleConfig backLeft;
  public final ResolvedModuleConfig backRight;
  public final CANBus canBus;
  public final String canBusName;
  public final OverPigeon pigeon;
  public final int pigeonId;
  public final ChassisProfile profile;
  public final SlipAwarePoseEstimator.Config estimatorConfig;
  public final HeadingController headingController;
  public final SwerveDodge.Config dodgeConfig;
  public final double batteryVoltageFloorV;
  public final double minDrivetrainBudgetAmps;
  public final double maxDrivetrainBudgetAmps;
  public final double brakeDragKSAmps;
  public final double brakeDragKVAmpsPerWheelRps;

  private SwerveChassisConfig(Builder b) {
    this.profile = b.profileBuilder.build();
    this.canBusName = b.canBusName != null ? b.canBusName : "";
    this.canBus = b.canBus != null ? b.canBus : new CANBus(this.canBusName);
    if (b.pigeon == null && b.pigeonId < 0) {
      throw new IllegalStateException("Either pigeon(OverPigeon) or pigeonId(int) must be set");
    }
    this.pigeon = b.pigeon;
    this.pigeonId = b.pigeonId;

    double derivedKV = this.profile.derivedKVVoltsPerWheelRps();
    double derivedTurnKV = this.profile.derivedTurnKVVoltsPerAzimuthRps();
    double motorROhms = this.profile.driveMotorResistanceOhms();
    // Backlash-stable 1 kHz TorqueCurrentFOC proportional gain (~15.5 A/wheel_rps = ~2.2
    // A/rotor_rps on Kraken X60 7.03:1, well below the 1 kHz lash limit while keeping crisp
    // tracking).
    double slot1Kp = MathUtil.clamp(0.45 * derivedKV / motorROhms, 12.0, 18.0);

    this.frontLeft = resolveModule(b, b.frontLeftWiring, derivedKV, derivedTurnKV, slot1Kp);
    this.frontRight = resolveModule(b, b.frontRightWiring, derivedKV, derivedTurnKV, slot1Kp);
    this.backLeft = resolveModule(b, b.backLeftWiring, derivedKV, derivedTurnKV, slot1Kp);
    this.backRight = resolveModule(b, b.backRightWiring, derivedKV, derivedTurnKV, slot1Kp);

    this.brakeDragKSAmps = this.frontLeft.driveMotorConfigInternal().Slot1.kS;
    this.brakeDragKVAmpsPerWheelRps = this.frontLeft.driveMotorConfigInternal().Slot1.kV;
    this.estimatorConfig = new SlipAwarePoseEstimator.Config(b.estimatorConfig);
    this.headingController =
        b.headingController != null
            ? b.headingController
            : HeadingController.fromProfile(this.profile);
    this.dodgeConfig = b.dodgeConfig != null ? b.dodgeConfig : new SwerveDodge.Config();
    this.batteryVoltageFloorV = b.batteryVoltageFloorV;
    this.minDrivetrainBudgetAmps = b.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = b.maxDrivetrainBudgetAmps;
  }

  /** Returns the four resolved module configs in FL, FR, BL, BR order. */
  public ResolvedModuleConfig[] modules() {
    return new ResolvedModuleConfig[] {frontLeft, frontRight, backLeft, backRight};
  }

  private ResolvedModuleConfig resolveModule(
      Builder b,
      ModuleWiring wiring,
      double derivedKV,
      double derivedTurnKV,
      double slot1Kp) {
    if (wiring == null) {
      throw new NullPointerException("All four swerve modules must be configured via modules(...)");
    }

    double statorLimit = this.profile.statorCurrentLimitAmps();
    double supplyLimit = this.profile.supplyCurrentLimitAmps();
    double wheelDiameter = this.profile.wheelRadiusMeters() * 2.0;
    double driveRatio = this.profile.driveGearRatio();
    double turnRatio = this.profile.turnGearRatio();

    TalonFXConfiguration driveCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(statorLimit)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(supplyLimit)
                    .withSupplyCurrentLowerLimit(b.supplyCurrentLowerLimitAmps)
                    .withSupplyCurrentLowerTime(0.5))
            .withTorqueCurrent(
                new TorqueCurrentConfigs()
                    .withPeakForwardTorqueCurrent(statorLimit)
                    .withPeakReverseTorqueCurrent(-statorLimit)
                    .withTorqueNeutralDeadband(1.0))
            .withVoltage(
                new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(wiring.driveInverted())
                    .withNeutralMode(NeutralModeValue.Brake));
    driveCfg.Feedback.withSensorToMechanismRatio(driveRatio);
    driveCfg.Slot0.withKV(derivedKV).withKS(0.2).withKP(0.5);
    driveCfg.Slot1.withKP(slot1Kp)
        .withKV(0.35)
        .withKS(1.5)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    CanCoderConfig encoderCfg = new CanCoderConfig();
    encoderCfg.CanCoderId = wiring.canCoderId();
    encoderCfg.Offset = wiring.encoderOffsetRotations();

    TalonFXConfiguration turnCfg =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(80.0)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(b.turnSupplyCurrentLimitAmps)
                    .withSupplyCurrentLowerLimit(40.0)
                    .withSupplyCurrentLowerTime(0.2))
            .withVoltage(
                new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(wiring.turnInverted())
                    .withNeutralMode(NeutralModeValue.Coast));
    turnCfg.ClosedLoopGeneral.withContinuousWrap(true);
    turnCfg.Feedback.withFeedbackRemoteSensorID(encoderCfg.CanCoderId)
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withRotorToSensorRatio(turnRatio);
    turnCfg.Slot0.withKP(b.turnKP).withKD(b.turnKD).withKS(b.turnKS).withKV(derivedTurnKV);

    if (b.driveMotorCustomizer != null) {
      b.driveMotorCustomizer.accept(driveCfg);
    }
    if (b.turnMotorCustomizer != null) {
      b.turnMotorCustomizer.accept(turnCfg);
    }
    if (b.canCoderCustomizer != null) {
      b.canCoderCustomizer.accept(encoderCfg);
    }

    DriveControlMode mode =
        b.driveControlMode != null
            ? b.driveControlMode
            : DriveControlMode.PREFER_TORQUE_CURRENT_FOC;
    boolean useTorqueCurrent =
        mode == DriveControlMode.VELOCITY_TORQUE_CURRENT_FOC
            || (mode == DriveControlMode.PREFER_TORQUE_CURRENT_FOC && b.useFOCDrive);

    return new ResolvedModuleConfig(
        wiring.name(),
        this.canBus,
        wiring.driveMotorId(),
        wiring.turnMotorId(),
        wheelDiameter,
        driveRatio,
        turnRatio,
        b.useFOCDrive,
        b.useFOCTurn,
        mode,
        useTorqueCurrent,
        b.turnDeadbandDegrees,
        driveCfg,
        turnCfg,
        encoderCfg);
  }

  public static Builder builder() {
    return new Builder();
  }

  public static final class Builder {
    private CANBus canBus;
    private String canBusName;
    private OverPigeon pigeon;
    private int pigeonId = -1;
    private ModuleWiring frontLeftWiring;
    private ModuleWiring frontRightWiring;
    private ModuleWiring backLeftWiring;
    private ModuleWiring backRightWiring;
    private DriveControlMode driveControlMode;
    private boolean useFOCDrive = true;
    private boolean useFOCTurn = true;
    private double supplyCurrentLowerLimitAmps = 40.0;
    private double turnSupplyCurrentLimitAmps = 40.0;
    private double turnKP = 75.0;
    private double turnKD = 0.40;
    private double turnKS = 0.15;
    private double turnDeadbandDegrees = 0.5;
    private Consumer<TalonFXConfiguration> driveMotorCustomizer;
    private Consumer<TalonFXConfiguration> turnMotorCustomizer;
    private Consumer<CanCoderConfig> canCoderCustomizer;
    private final ChassisProfile.Builder profileBuilder = ChassisProfile.builder();
    private SlipAwarePoseEstimator.Config estimatorConfig = new SlipAwarePoseEstimator.Config();
    private HeadingController headingController;
    private SwerveDodge.Config dodgeConfig;
    private double batteryVoltageFloorV = 9.4;
    private double minDrivetrainBudgetAmps = 55.0;
    private double maxDrivetrainBudgetAmps = 115.0;

    public Builder canBus(String name) {
      this.canBusName = Objects.requireNonNull(name, "name");
      this.canBus = null;
      return this;
    }

    public Builder canBus(CANBus bus) {
      this.canBus = Objects.requireNonNull(bus, "bus");
      this.canBusName = bus.getName();
      return this;
    }

    public Builder pigeon(OverPigeon pigeon) {
      this.pigeon = Objects.requireNonNull(pigeon, "pigeon");
      return this;
    }

    public Builder pigeonId(int id) {
      this.pigeonId = id;
      return this;
    }

    /** Sets symmetric rectangular module placement from full wheelbase (X) and trackwidth (Y). */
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

    public Builder moduleLocations(Translation2d... locations) {
      profileBuilder.moduleLocations(locations);
      return this;
    }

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

    public Builder drivetrain(
        DCMotor driveMotor,
        DCMotor turnMotor,
        double driveGearRatio,
        double turnGearRatio,
        double wheelDiameterMeters) {
      profileBuilder.turnMotor(turnMotor);
      return drivetrain(driveMotor, driveGearRatio, turnGearRatio, wheelDiameterMeters);
    }

    public Builder turnMotor(DCMotor turnMotor) {
      profileBuilder.turnMotor(turnMotor);
      return this;
    }

    /** Configures the four swerve modules from immutable per-module wiring identities. */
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

    public Builder useFOC(boolean drive, boolean turn) {
      this.useFOCDrive = drive;
      this.useFOCTurn = turn;
      return this;
    }

    public Builder turnPid(double kP, double kD, double kS) {
      this.turnKP = kP;
      this.turnKD = kD;
      this.turnKS = kS;
      return this;
    }

    public Builder turnDeadbandDegrees(double deadbandDegrees) {
      this.turnDeadbandDegrees = Math.max(0.0, deadbandDegrees);
      return this;
    }

    public Builder supplyCurrentLowerLimitAmps(double lowerLimitAmps) {
      this.supplyCurrentLowerLimitAmps = lowerLimitAmps;
      return this;
    }

    public Builder turnSupplyCurrentLimitAmps(double limitAmps) {
      this.turnSupplyCurrentLimitAmps = limitAmps;
      return this;
    }

    /**
     * Optional targeted customizer applied to every resolved drive {@link TalonFXConfiguration}
     * before finalization (keeps {@code Slot1} brake-drag cancellation in sync automatically).
     */
    public Builder configureDriveMotor(Consumer<TalonFXConfiguration> customizer) {
      this.driveMotorCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    /** Optional targeted customizer applied to every resolved turn {@link TalonFXConfiguration}. */
    public Builder configureTurnMotor(Consumer<TalonFXConfiguration> customizer) {
      this.turnMotorCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    /** Optional targeted customizer applied to every resolved {@link CanCoderConfig}. */
    public Builder configureCanCoder(Consumer<CanCoderConfig> customizer) {
      this.canCoderCustomizer = Objects.requireNonNull(customizer, "customizer");
      return this;
    }

    public Builder massKg(double massKg) {
      profileBuilder.massKg(massKg);
      return this;
    }

    public Builder moiKgM2(double moiKgM2) {
      profileBuilder.moiKgM2(moiKgM2);
      return this;
    }

    public Builder centerOfMass(Translation3d fixedCom) {
      profileBuilder.centerOfMass(fixedCom);
      return this;
    }

    public Builder centerOfMass(Supplier<Translation3d> comSupplier) {
      profileBuilder.centerOfMass(comSupplier);
      return this;
    }

    public Builder currentLimitsAmps(double statorLimitAmps, double supplyLimitAmps) {
      profileBuilder
          .statorCurrentLimitAmps(statorLimitAmps)
          .supplyCurrentLimitAmps(supplyLimitAmps);
      return this;
    }

    public Builder driveControlMode(DriveControlMode mode) {
      this.driveControlMode = Objects.requireNonNull(mode, "mode");
      return this;
    }

    public Builder batteryBudget(double voltageFloorV, double minBudgetA, double maxBudgetA) {
      this.batteryVoltageFloorV = voltageFloorV;
      this.minDrivetrainBudgetAmps = minBudgetA;
      this.maxDrivetrainBudgetAmps = maxBudgetA;
      return this;
    }

    public Builder estimatorConfig(SlipAwarePoseEstimator.Config config) {
      this.estimatorConfig = Objects.requireNonNull(config, "config");
      return this;
    }

    public Builder headingController(HeadingController controller) {
      this.headingController = Objects.requireNonNull(controller, "controller");
      return this;
    }

    public Builder dodgeConfig(SwerveDodge.Config config) {
      this.dodgeConfig = Objects.requireNonNull(config, "config");
      return this;
    }

    public SwerveChassisConfig build() {
      return new SwerveChassisConfig(this);
    }
  }
}
