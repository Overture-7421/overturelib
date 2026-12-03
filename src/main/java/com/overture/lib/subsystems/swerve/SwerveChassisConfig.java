// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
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
  public final OverPigeon pigeon;
  public final AccelerationSource accelerationSource;
  public final ChassisProfile profile;
  public final SlipAwarePoseEstimator.Config estimatorConfig;
  public final HeadingController headingController;
  public final double batteryVoltageFloorV;
  public final double minDrivetrainBudgetAmps;
  public final double maxDrivetrainBudgetAmps;

  private SwerveChassisConfig(Builder b) {
    this.frontLeft = new SwerveModuleConfig(Objects.requireNonNull(b.frontLeft, "frontLeft"));
    this.frontRight = new SwerveModuleConfig(Objects.requireNonNull(b.frontRight, "frontRight"));
    this.backLeft = new SwerveModuleConfig(Objects.requireNonNull(b.backLeft, "backLeft"));
    this.backRight = new SwerveModuleConfig(Objects.requireNonNull(b.backRight, "backRight"));

    this.profile = b.profileBuilder.build();
    double derivedKV = this.profile.derivedKVVoltsPerWheelRps();
    double derivedTurnKV = this.profile.derivedTurnKVVoltsPerAzimuthRps();

    // Propagate shared drivetrain facts and auto-derived kV onto each module if not overridden.
    for (SwerveModuleConfig m :
        new SwerveModuleConfig[] {frontLeft, frontRight, backLeft, backRight}) {
      if (b.canBus != null) m.CanBus = b.canBus;
      if (b.driveControlMode != null) m.driveControlMode = b.driveControlMode;
      if (b.wheelDiameterMeters > 0.0) m.WheelDiameter = b.wheelDiameterMeters;
      if (b.driveGearRatio > 0.0) m.DriveGearRatio = b.driveGearRatio;
      if (b.turnGearRatio > 0.0) m.TurnGearRatio = b.turnGearRatio;
      if (m.DriveMotorConfig.Slot0.kV == 0.0) {
        m.DriveMotorConfig.Slot0.kV = derivedKV;
      }
      if (m.DriveMotorConfig.Slot0.kS == 0.0) {
        m.DriveMotorConfig.Slot0.kS = 0.2;
      }
      if (m.DriveMotorConfig.Slot0.kP == 0.0) {
        m.DriveMotorConfig.Slot0.kP = 0.6;
      }
      // Seed azimuth velocity feedforward kV (volts per mechanism rps) so continuous module
      // rotation during spin-while-moving has zero back-EMF lag.
      if (m.TurnMotorConfig.Slot0.kV == 0.0) {
        m.TurnMotorConfig.Slot0.kV = derivedTurnKV;
      }
      if (m.TurnMotorConfig.Slot0.kP == 0.0) {
        m.TurnMotorConfig.Slot0.kP = 75.0;
        m.TurnMotorConfig.Slot0.kD = 0.40;
        m.TurnMotorConfig.Slot0.kS = 0.15;
      }
      // Seed torque-current velocity defaults in Slot1 when untouched (amps per wheel rps).
      if (m.DriveMotorConfig.Slot1.kP == 0.0 && m.DriveMotorConfig.Slot1.kS == 0.0) {
        double motorROhms =
            Math.max(
                0.01,
                profile.driveMotor().nominalVoltageVolts
                    / Math.max(1.0, profile.driveMotor().stallCurrentAmps));
        m.DriveMotorConfig.Slot1.kP = MathUtil.clamp(0.85 * derivedKV / motorROhms, 22.0, 32.0);
        m.DriveMotorConfig.Slot1.kV = 0.45;
        m.DriveMotorConfig.Slot1.kS = 2.0;
      }
    }

    if (b.pigeon != null) {
      this.pigeon = b.pigeon;
    } else if (b.pigeonId >= 0) {
      this.pigeon = new OverPigeon(b.pigeonId, b.canBus != null ? b.canBus : frontLeft.CanBus);
    } else {
      throw new IllegalStateException("Either pigeon(OverPigeon) or pigeonId(int) must be set");
    }

    this.accelerationSource =
        b.accelerationSource != null ? b.accelerationSource : AccelerationSource.auto(this.pigeon);
    this.estimatorConfig = new SlipAwarePoseEstimator.Config(b.estimatorConfig);
    this.headingController =
        b.headingController != null
            ? b.headingController
            : HeadingController.fromProfile(this.profile);
    this.batteryVoltageFloorV = b.batteryVoltageFloorV;
    this.minDrivetrainBudgetAmps = b.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = b.maxDrivetrainBudgetAmps;
  }

  public static Builder builder() {
    return new Builder();
  }

  public static final class Builder {
    private CANBus canBus;
    private OverPigeon pigeon;
    private int pigeonId = -1;
    private AccelerationSource accelerationSource;
    private SwerveModuleConfig frontLeft;
    private SwerveModuleConfig frontRight;
    private SwerveModuleConfig backLeft;
    private SwerveModuleConfig backRight;
    private double wheelDiameterMeters = 0.0;
    private double driveGearRatio = 0.0;
    private double turnGearRatio = 0.0;
    private DriveControlMode driveControlMode;
    private final ChassisProfile.Builder profileBuilder = ChassisProfile.builder();
    private SlipAwarePoseEstimator.Config estimatorConfig = new SlipAwarePoseEstimator.Config();
    private HeadingController headingController;
    private double batteryVoltageFloorV = 9.4;
    private double minDrivetrainBudgetAmps = 55.0;
    private double maxDrivetrainBudgetAmps = 115.0;

    public Builder canBus(String name) {
      this.canBus = new CANBus(name);
      return this;
    }

    public Builder canBus(CANBus bus) {
      this.canBus = Objects.requireNonNull(bus, "bus");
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

    public Builder accelerationSource(AccelerationSource source) {
      this.accelerationSource = Objects.requireNonNull(source, "source");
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
