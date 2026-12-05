// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.SwerveModuleConfig.DriveControlMode;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Declarative configuration for {@link SwerveChassis}, built from CAD facts (module locations,
 * wheel diameter, gear ratios, motor models, mass, and center of mass).
 */
public final class SwerveChassisConfig {
  public final SwerveModuleConfig frontLeft;
  public final SwerveModuleConfig frontRight;
  public final SwerveModuleConfig backLeft;
  public final SwerveModuleConfig backRight;
  public final String canBusName;
  public final OverPigeon pigeon;
  public final int pigeonId;
  public final ChassisProfile profile;
  public final SlipAwarePoseEstimator.Config estimatorConfig;
  public final HeadingController headingController;
  public final double batteryVoltageFloorV;
  public final double minDrivetrainBudgetAmps;
  public final double maxDrivetrainBudgetAmps;

  private SwerveChassisConfig(Builder b) {
    this.profile = b.profileBuilder.build();
    this.canBusName = b.canBusName != null ? b.canBusName : "";
    if (b.pigeon == null && b.pigeonId < 0) {
      throw new IllegalStateException("Either pigeon(OverPigeon) or pigeonId(int) must be set");
    }
    this.pigeon = b.pigeon;
    this.pigeonId = b.pigeonId;

    double derivedKV = this.profile.derivedKVVoltsPerWheelRps();
    double derivedTurnKV = this.profile.derivedTurnKVVoltsPerAzimuthRps();
    double motorROhms =
        Math.max(
            0.01,
            this.profile.driveMotor().nominalVoltageVolts
                / Math.max(1.0, this.profile.driveMotor().stallCurrentAmps));
    // Backlash-stable 1 kHz TorqueCurrentFOC proportional gain (~15.5 A/wheel_rps = ~2.2
    // A/rotor_rps
    // on Kraken X60 7.03:1, well below the 1 kHz lash limit while keeping crisp tracking).
    double slot1Kp = MathUtil.clamp(0.45 * derivedKV / motorROhms, 12.0, 18.0);

    this.frontLeft =
        resolveModule(b, b.frontLeftWiring, b.frontLeft, derivedKV, derivedTurnKV, slot1Kp);
    this.frontRight =
        resolveModule(b, b.frontRightWiring, b.frontRight, derivedKV, derivedTurnKV, slot1Kp);
    this.backLeft =
        resolveModule(b, b.backLeftWiring, b.backLeft, derivedKV, derivedTurnKV, slot1Kp);
    this.backRight =
        resolveModule(b, b.backRightWiring, b.backRight, derivedKV, derivedTurnKV, slot1Kp);

    this.estimatorConfig = new SlipAwarePoseEstimator.Config(b.estimatorConfig);
    this.headingController =
        b.headingController != null
            ? b.headingController
            : HeadingController.fromProfile(this.profile);
    this.batteryVoltageFloorV = b.batteryVoltageFloorV;
    this.minDrivetrainBudgetAmps = b.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = b.maxDrivetrainBudgetAmps;
  }

  private SwerveModuleConfig resolveModule(
      Builder b,
      ModuleWiring wiring,
      SwerveModuleConfig legacy,
      double derivedKV,
      double derivedTurnKV,
      double slot1Kp) {
    SwerveModuleConfig m;
    if (wiring != null) {
      m = new SwerveModuleConfig(wiring.driveMotorId(), wiring.turnMotorId());
      m.ModuleName = wiring.name();
      if (b.canBus != null) m.CanBus = b.canBus;
      m.EncoderConfig.CanCoderId = wiring.canCoderId();
      m.EncoderConfig.Offset = wiring.encoderOffsetRotations();
      m.useFOCDrive = b.useFOCDrive;
      m.useFOCTurn = b.useFOCTurn;
      m.DriveMotorConfig.MotorOutput.Inverted = wiring.driveInverted();
      m.TurnMotorConfig.MotorOutput.Inverted = wiring.turnInverted();
      m.DriveMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = b.supplyCurrentLowerLimitAmps;
      m.DriveMotorConfig.CurrentLimits.SupplyCurrentLimit = this.profile.supplyCurrentLimitAmps();
      m.DriveMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      m.DriveMotorConfig.CurrentLimits.StatorCurrentLimit = this.profile.statorCurrentLimitAmps();
      m.TurnMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      m.TurnMotorConfig.CurrentLimits.SupplyCurrentLimit = b.turnSupplyCurrentLimitAmps;
      m.TurnMotorConfig.Slot0.withKP(b.turnKP).withKD(b.turnKD).withKS(b.turnKS);
    } else if (legacy != null) {
      m = new SwerveModuleConfig(legacy);
      if (b.canBus != null) m.CanBus = b.canBus;
    } else {
      throw new NullPointerException("All four swerve modules must be configured via modules(...)");
    }

    if (b.driveControlMode != null) m.driveControlMode = b.driveControlMode;
    if (b.wheelDiameterMeters > 0.0) m.WheelDiameter = b.wheelDiameterMeters;
    if (b.driveGearRatio > 0.0) m.DriveGearRatio = b.driveGearRatio;
    if (b.turnGearRatio > 0.0) m.TurnGearRatio = b.turnGearRatio;
    double statorLimit = this.profile.statorCurrentLimitAmps();
    m.DriveMotorConfig.TorqueCurrent.PeakForwardTorqueCurrent = statorLimit;
    m.DriveMotorConfig.TorqueCurrent.PeakReverseTorqueCurrent = -statorLimit;
    if (m.DriveMotorConfig.TorqueCurrent.TorqueNeutralDeadband == 0.0) {
      m.DriveMotorConfig.TorqueCurrent.TorqueNeutralDeadband = 1.0;
    }
    if (m.DriveMotorConfig.Slot0.kV == 0.0) m.DriveMotorConfig.Slot0.kV = derivedKV;
    if (m.DriveMotorConfig.Slot0.kS == 0.0) m.DriveMotorConfig.Slot0.kS = 0.2;
    if (m.DriveMotorConfig.Slot0.kP == 0.0) m.DriveMotorConfig.Slot0.kP = 0.5;
    if (m.TurnMotorConfig.Slot0.kV == 0.0) m.TurnMotorConfig.Slot0.kV = derivedTurnKV;
    if (m.TurnMotorConfig.Slot0.kP == 0.0) {
      m.TurnMotorConfig.Slot0.kP = b.turnKP;
      m.TurnMotorConfig.Slot0.kD = b.turnKD;
      m.TurnMotorConfig.Slot0.kS = b.turnKS;
    }
    if (m.DriveMotorConfig.Slot1.kP == 0.0 && m.DriveMotorConfig.Slot1.kS == 0.0) {
      m.DriveMotorConfig.Slot1.kP = slot1Kp;
      m.DriveMotorConfig.Slot1.kV = 0.35;
      m.DriveMotorConfig.Slot1.kS = 1.5;
      m.DriveMotorConfig.Slot1.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;
    }
    return m;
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
    private SwerveModuleConfig frontLeft;
    private SwerveModuleConfig frontRight;
    private SwerveModuleConfig backLeft;
    private SwerveModuleConfig backRight;
    private double wheelDiameterMeters = 0.0;
    private double driveGearRatio = 0.0;
    private double turnGearRatio = 0.0;
    private DriveControlMode driveControlMode;
    private boolean useFOCDrive = true;
    private boolean useFOCTurn = true;
    private double supplyCurrentLowerLimitAmps = 40.0;
    private double turnSupplyCurrentLimitAmps = 40.0;
    private double turnKP = 75.0;
    private double turnKD = 0.40;
    private double turnKS = 0.15;
    private final ChassisProfile.Builder profileBuilder = ChassisProfile.builder();
    private SlipAwarePoseEstimator.Config estimatorConfig = new SlipAwarePoseEstimator.Config();
    private HeadingController headingController;
    private double batteryVoltageFloorV = 9.4;
    private double minDrivetrainBudgetAmps = 55.0;
    private double maxDrivetrainBudgetAmps = 115.0;

    public Builder canBus(String name) {
      this.canBusName = Objects.requireNonNull(name, "name");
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
      this.driveGearRatio = driveGearRatio;
      this.turnGearRatio = turnGearRatio;
      this.wheelDiameterMeters = wheelDiameterMeters;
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

    public Builder modules(
        SwerveModuleConfig frontLeft,
        SwerveModuleConfig frontRight,
        SwerveModuleConfig backLeft,
        SwerveModuleConfig backRight) {
      this.frontLeft = frontLeft;
      this.frontRight = frontRight;
      this.backLeft = backLeft;
      this.backRight = backRight;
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

    public Builder supplyCurrentLowerLimitAmps(double lowerLimitAmps) {
      this.supplyCurrentLowerLimitAmps = lowerLimitAmps;
      return this;
    }

    public Builder turnSupplyCurrentLimitAmps(double limitAmps) {
      this.turnSupplyCurrentLimitAmps = limitAmps;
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

    public SwerveChassisConfig build() {
      return new SwerveChassisConfig(this);
    }
  }
}
