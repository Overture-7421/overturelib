// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Physical description of a 4-module swerve drivetrain derived from CAD facts alone.
 *
 * <p>No hand-tuned acceleration caps or empirical motor constants are needed here: free speed,
 * nominal velocity feedforward, torque-per-amp, and back-EMF force envelopes are all derived from
 * the motor model, gear ratio, and wheel geometry.
 */
public final class ChassisProfile {
  /** Standard gravity in meters per second squared. */
  public static final double kGravityMps2 = 9.80665;

  /** Neutral starting tire-carpet coefficient of friction before online adaptation. */
  public static final double kDefaultCoF = 1.0;

  /** Default drivetrain mechanical efficiency (gearbox + bearings). */
  public static final double kDefaultEfficiency = 0.90;

  private final double massKg;
  private final double moiKgM2;
  private final Translation2d[] moduleLocations;
  private final double wheelRadiusMeters;
  private final double driveGearRatio;
  private final double turnGearRatio;
  private final double driveEfficiency;
  private final DCMotor driveMotor;
  private final DCMotor turnMotor;
  private final double statorCurrentLimitAmps;
  private final double supplyCurrentLimitAmps;
  private final double defaultCoF;
  private final double maxAzimuthRadPerSec;
  private final Supplier<Translation3d> centerOfMassSupplier;

  private ChassisProfile(Builder b) {
    this.massKg = b.massKg;
    this.moduleLocations = b.moduleLocations.clone();
    this.moiKgM2 = b.moiKgM2 > 0.0 ? b.moiKgM2 : estimateMoi(b.massKg, this.moduleLocations);
    this.wheelRadiusMeters = b.wheelRadiusMeters;
    this.driveGearRatio = b.driveGearRatio;
    this.turnGearRatio = b.turnGearRatio;
    this.driveEfficiency = b.driveEfficiency;
    this.driveMotor = b.driveMotor;
    this.turnMotor = b.turnMotor;
    this.statorCurrentLimitAmps = b.statorCurrentLimitAmps;
    this.supplyCurrentLimitAmps = b.supplyCurrentLimitAmps;
    this.defaultCoF = b.defaultCoF;
    this.maxAzimuthRadPerSec =
        b.maxAzimuthRadPerSec > 0.0
            ? b.maxAzimuthRadPerSec
            : Math.max(8.0, this.turnMotor.freeSpeedRadPerSec / this.turnGearRatio);
    this.centerOfMassSupplier = b.centerOfMassSupplier;
  }

  private static double estimateMoi(double massKg, Translation2d[] locations) {
    double maxX = 0.0;
    double maxY = 0.0;
    for (Translation2d loc : locations) {
      maxX = Math.max(maxX, Math.abs(loc.getX()));
      maxY = Math.max(maxY, Math.abs(loc.getY()));
    }
    // Approximate robot footprint as 1.35x the module span (includes frame + bumpers).
    double length = 2.0 * maxX * 1.35;
    double width = 2.0 * maxY * 1.35;
    return (1.0 / 12.0) * massKg * (length * length + width * width);
  }

  public double massKg() {
    return massKg;
  }

  public double moiKgM2() {
    return moiKgM2;
  }

  public Translation2d[] moduleLocations() {
    return moduleLocations.clone();
  }

  Translation2d moduleLocation(int index) {
    return moduleLocations[index];
  }

  public int moduleCount() {
    return moduleLocations.length;
  }

  public double wheelRadiusMeters() {
    return wheelRadiusMeters;
  }

  public double wheelCircumferenceMeters() {
    return 2.0 * Math.PI * wheelRadiusMeters;
  }

  public double driveGearRatio() {
    return driveGearRatio;
  }

  public double turnGearRatio() {
    return turnGearRatio;
  }

  public double driveEfficiency() {
    return driveEfficiency;
  }

  public DCMotor driveMotor() {
    return driveMotor;
  }

  public DCMotor turnMotor() {
    return turnMotor;
  }

  public double statorCurrentLimitAmps() {
    return statorCurrentLimitAmps;
  }

  public double supplyCurrentLimitAmps() {
    return supplyCurrentLimitAmps;
  }

  public double defaultCoF() {
    return defaultCoF;
  }

  public double maxAzimuthRadPerSec() {
    return maxAzimuthRadPerSec;
  }

  /** Current 3D center of mass in the robot frame (+X forward, +Y left, +Z up from floor). */
  public Translation3d currentCenterOfMass() {
    Translation3d com = centerOfMassSupplier.get();
    return com != null ? com : new Translation3d(0.0, 0.0, 0.25);
  }

  /** Theoretical free wheel speed at nominal motor voltage, in m/s. */
  public double maxModuleSpeedMetersPerSec() {
    return (driveMotor.freeSpeedRadPerSec / driveGearRatio) * wheelRadiusMeters;
  }

  /** Derived nominal voltage feedforward kV in volts per wheel rotation per second. */
  public double derivedKVVoltsPerWheelRps() {
    double freeWheelRps = (driveMotor.freeSpeedRadPerSec / driveGearRatio) / (2.0 * Math.PI);
    return driveMotor.nominalVoltageVolts / freeWheelRps;
  }

  /** Derived nominal voltage feedforward kV in volts per module azimuth rotation per second. */
  public double derivedTurnKVVoltsPerAzimuthRps() {
    double freeAzimuthRps = (turnMotor.freeSpeedRadPerSec / turnGearRatio) / (2.0 * Math.PI);
    return turnMotor.nominalVoltageVolts / Math.max(1e-3, freeAzimuthRps);
  }

  /** Motor stator current (A) needed to produce 1 Newton of longitudinal tire force. */
  public double statorAmpsPerNewton() {
    return wheelRadiusMeters / (driveMotor.KtNMPerAmp * driveGearRatio * driveEfficiency);
  }

  /** Longitudinal tire force (N) produced per amp of motor stator current. */
  public double newtonsPerStatorAmp() {
    return (driveMotor.KtNMPerAmp * driveGearRatio * driveEfficiency) / wheelRadiusMeters;
  }

  /** Effective drive motor winding resistance (ohms), floored for numerical safety. */
  public double driveMotorResistanceOhms() {
    return Math.max(0.01, driveMotor.rOhms);
  }

  /** Average Euclidean distance from chassis center to the four swerve modules, in meters. */
  public double averageWheelRadiusMeters() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      Translation2d loc = moduleLocations[i];
      sum += Math.hypot(loc.getX(), loc.getY());
    }
    return sum * 0.25;
  }

  /**
   * Minimum horizontal support-polygon margin from {@code com} to the module bounding box, in
   * meters, used for anti-tip acceleration limits.
   */
  public double minSupportMarginMeters(Translation3d com) {
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double minY = Double.POSITIVE_INFINITY;
    double maxY = Double.NEGATIVE_INFINITY;
    for (int i = 0; i < 4; i++) {
      Translation2d loc = moduleLocations[i];
      minX = Math.min(minX, loc.getX());
      maxX = Math.max(maxX, loc.getX());
      minY = Math.min(minY, loc.getY());
      maxY = Math.max(maxY, loc.getY());
    }
    double marginX = Math.min(maxX - com.getX(), com.getX() - minX);
    double marginY = Math.min(maxY - com.getY(), com.getY() - minY);
    return Math.max(0.05, Math.min(marginX, marginY));
  }

  /**
   * Maximum longitudinal force (N) one drive wheel can produce at its current linear speed and live
   * battery voltage, respecting both the stator current limit and back-EMF headroom.
   *
   * <p>When braking (opposing current motion), back-EMF assists braking current, so only the stator
   * current limit bounds the force.
   */
  public double maxMotorForceNewtons(
      double wheelSpeedMps, double batteryVoltageV, boolean accelerating) {
    double statorLimitForce = statorCurrentLimitAmps * newtonsPerStatorAmp();
    if (!accelerating) {
      return statorLimitForce;
    }
    double rotorOmega = (Math.abs(wheelSpeedMps) / wheelRadiusMeters) * driveGearRatio;
    double backEmfV = rotorOmega / driveMotor.KvRadPerSecPerVolt;
    double availableV = Math.max(0.0, batteryVoltageV - backEmfV);
    double voltageLimitedCurrentA = availableV / driveMotor.rOhms;
    double effectiveCurrentA = Math.min(statorCurrentLimitAmps, voltageLimitedCurrentA);
    return Math.max(0.0, effectiveCurrentA * newtonsPerStatorAmp());
  }

  /**
   * Estimates the nonnegative battery supply current (A) drawn by one drive motor producing force
   * {@code forceNewtons} at linear wheel speed {@code wheelSpeedMps}.
   */
  public double estimateSupplyCurrentAmps(
      double forceNewtons, double wheelSpeedMps, double batteryVoltageV) {
    double statorA = forceNewtons * statorAmpsPerNewton();
    double rotorOmega = (wheelSpeedMps / wheelRadiusMeters) * driveGearRatio;
    double motorV = rotorOmega / driveMotor.KvRadPerSecPerVolt + statorA * driveMotor.rOhms;
    double electricalPowerW = motorV * statorA;
    if (electricalPowerW <= 0.0 || batteryVoltageV <= 1.0) {
      return 0.0;
    }
    return electricalPowerW / batteryVoltageV;
  }

  public static Builder builder() {
    return new Builder();
  }

  public static final class Builder {
    private double massKg = 55.0;
    private double moiKgM2 = 0.0;
    private Translation2d[] moduleLocations =
        new Translation2d[] {
          new Translation2d(0.28, 0.28),
          new Translation2d(0.28, -0.28),
          new Translation2d(-0.28, 0.28),
          new Translation2d(-0.28, -0.28)
        };
    private double wheelRadiusMeters = 0.0508;
    private double driveGearRatio = 6.75;
    private double turnGearRatio = 21.428571428571427;
    private double driveEfficiency = kDefaultEfficiency;
    private DCMotor driveMotor = DCMotor.getKrakenX60Foc(1);
    private DCMotor turnMotor = DCMotor.getKrakenX44Foc(1);
    private double statorCurrentLimitAmps = 80.0;
    private double supplyCurrentLimitAmps = 60.0;
    private double defaultCoF = kDefaultCoF;
    private double maxAzimuthRadPerSec = 0.0;
    private Supplier<Translation3d> centerOfMassSupplier = () -> new Translation3d(0.0, 0.0, 0.25);

    public Builder massKg(double massKg) {
      this.massKg = Math.max(5.0, massKg);
      return this;
    }

    public Builder moiKgM2(double moiKgM2) {
      this.moiKgM2 = Math.max(0.0, moiKgM2);
      return this;
    }

    public Builder moduleLocations(Translation2d... locations) {
      Objects.requireNonNull(locations, "locations");
      if (locations.length != 4) {
        throw new IllegalArgumentException("Expected 4 swerve module locations");
      }
      this.moduleLocations = locations.clone();
      return this;
    }

    public Builder wheelDiameterMeters(double diameterMeters) {
      this.wheelRadiusMeters = Math.max(0.01, diameterMeters * 0.5);
      return this;
    }

    public Builder driveGearRatio(double ratio) {
      this.driveGearRatio = Math.max(0.5, ratio);
      return this;
    }

    public Builder turnGearRatio(double ratio) {
      this.turnGearRatio = Math.max(0.5, ratio);
      return this;
    }

    public Builder driveEfficiency(double efficiency) {
      this.driveEfficiency = MathUtil.clamp(efficiency, 0.5, 1.0);
      return this;
    }

    public Builder driveMotor(DCMotor motor) {
      this.driveMotor = Objects.requireNonNull(motor, "motor");
      return this;
    }

    public Builder turnMotor(DCMotor motor) {
      this.turnMotor = Objects.requireNonNull(motor, "motor");
      return this;
    }

    public Builder statorCurrentLimitAmps(double amps) {
      this.statorCurrentLimitAmps = Math.max(10.0, amps);
      return this;
    }

    public Builder supplyCurrentLimitAmps(double amps) {
      this.supplyCurrentLimitAmps = Math.max(10.0, amps);
      return this;
    }

    public Builder defaultCoF(double mu) {
      this.defaultCoF = MathUtil.clamp(mu, 0.3, 2.0);
      return this;
    }

    public Builder maxAzimuthRadPerSec(double radPerSec) {
      this.maxAzimuthRadPerSec = Math.max(2.0, radPerSec);
      return this;
    }

    public Builder centerOfMass(Translation3d fixedCom) {
      Objects.requireNonNull(fixedCom, "fixedCom");
      this.centerOfMassSupplier = () -> fixedCom;
      return this;
    }

    public Builder centerOfMass(Supplier<Translation3d> comSupplier) {
      this.centerOfMassSupplier = Objects.requireNonNull(comSupplier, "comSupplier");
      return this;
    }

    public ChassisProfile build() {
      return new ChassisProfile(this);
    }
  }
}
