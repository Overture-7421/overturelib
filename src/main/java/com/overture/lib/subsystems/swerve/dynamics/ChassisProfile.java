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

  /** Builds an immutable {@code ChassisProfile} from validated builder fields. */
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

  /** Estimates chassis yaw moment of inertia (kg*m^2) from mass and expanded module span. */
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

  /**
   * Returns total robot mass including battery and bumpers, in kilograms.
   *
   * @return robot mass in kg
   */
  public double massKg() {
    return massKg;
  }

  /**
   * Returns the robot's rotational moment of inertia about the vertical Z axis, in {@code kg*m^2}.
   *
   * @return moment of inertia in {@code kg*m^2}
   */
  public double moiKgM2() {
    return moiKgM2;
  }

  /**
   * Returns a defensive copy of the four module locations in the robot frame (FL, FR, BL, BR). Use
   * this when constructing kinematics or inspecting module footprint geometry.
   *
   * @return 4-element array of module positions in meters
   */
  public Translation2d[] moduleLocations() {
    return moduleLocations.clone();
  }

  /** Returns module location {@code index} in robot meters without allocating a copy. */
  Translation2d moduleLocation(int index) {
    return moduleLocations[index];
  }

  /**
   * Returns the number of swerve modules (always 4 for standard swerve).
   *
   * @return module count
   */
  public int moduleCount() {
    return moduleLocations.length;
  }

  /**
   * Returns the wheel radius in meters.
   *
   * @return wheel radius in meters
   */
  public double wheelRadiusMeters() {
    return wheelRadiusMeters;
  }

  /**
   * Returns the wheel circumference ({@code 2 * pi * r}) in meters. Use this to convert between
   * wheel rotations/rps and linear distance/velocity.
   *
   * @return wheel circumference in meters
   */
  public double wheelCircumferenceMeters() {
    return 2.0 * Math.PI * wheelRadiusMeters;
  }

  /**
   * Returns the drive motor-to-wheel gear reduction ratio.
   *
   * @return drive gear ratio
   */
  public double driveGearRatio() {
    return driveGearRatio;
  }

  /**
   * Returns the steer motor-to-azimuth gear reduction ratio.
   *
   * @return turn gear ratio
   */
  public double turnGearRatio() {
    return turnGearRatio;
  }

  /**
   * Returns the assumed mechanical efficiency of the drive gearbox and bearings in {@code [0.5,
   * 1.0]}.
   *
   * @return drivetrain mechanical efficiency
   */
  public double driveEfficiency() {
    return driveEfficiency;
  }

  /**
   * Returns the WPILib {@link DCMotor} model for one drive motor.
   *
   * @return drive motor model
   */
  public DCMotor driveMotor() {
    return driveMotor;
  }

  /**
   * Returns the WPILib {@link DCMotor} model for one azimuth (steer) motor.
   *
   * @return turn motor model
   */
  public DCMotor turnMotor() {
    return turnMotor;
  }

  /**
   * Returns the per-motor drive stator current limit in amps.
   *
   * @return drive stator current limit in amps
   */
  public double statorCurrentLimitAmps() {
    return statorCurrentLimitAmps;
  }

  /**
   * Returns the per-motor drive supply current limit in amps.
   *
   * @return drive supply current limit in amps
   */
  public double supplyCurrentLimitAmps() {
    return supplyCurrentLimitAmps;
  }

  /**
   * Returns the starting carpet coefficient of friction ({@code mu}) used before online grip
   * adaptation converges.
   *
   * @return default friction coefficient {@code mu}
   */
  public double defaultCoF() {
    return defaultCoF;
  }

  /**
   * Returns the maximum azimuth slew rate in radians per second, derived from the turn motor and
   * gear ratio unless explicitly overridden.
   *
   * @return maximum steer rate in rad/s
   */
  public double maxAzimuthRadPerSec() {
    return maxAzimuthRadPerSec;
  }

  /**
   * Queries the current 3D center of mass in the robot frame (+X forward, +Y left, +Z up from
   * floor). Evaluates the configured COM supplier so tall elevators/arms update anti-tip margins
   * live.
   *
   * @return current 3D center of mass in meters
   */
  public Translation3d currentCenterOfMass() {
    Translation3d com = centerOfMassSupplier.get();
    return com != null ? com : new Translation3d(0.0, 0.0, 0.25);
  }

  /**
   * Returns the theoretical free linear wheel speed at nominal motor voltage, in meters per second.
   * Use this to scale joystick inputs or check achievable top speed for a candidate gear ratio.
   *
   * @return maximum theoretical module speed in m/s
   */
  public double maxModuleSpeedMetersPerSec() {
    return (driveMotor.freeSpeedRadPerSec / driveGearRatio) * wheelRadiusMeters;
  }

  /**
   * Returns the derived nominal drive voltage feedforward {@code kV} in volts per wheel rotation
   * per second. Used automatically by {@code SwerveChassisConfig} to seed TalonFX {@code Slot0.kV}.
   *
   * @return nominal drive {@code kV} in V / (wheel rps)
   */
  public double derivedKVVoltsPerWheelRps() {
    double freeWheelRps = (driveMotor.freeSpeedRadPerSec / driveGearRatio) / (2.0 * Math.PI);
    return driveMotor.nominalVoltageVolts / freeWheelRps;
  }

  /**
   * Returns the derived nominal azimuth voltage feedforward {@code kV} in volts per azimuth
   * rotation per second. Used automatically by {@code SwerveChassisConfig} to seed steer {@code
   * Slot0.kV}.
   *
   * @return nominal turn {@code kV} in V / (azimuth rps)
   */
  public double derivedTurnKVVoltsPerAzimuthRps() {
    double freeAzimuthRps = (turnMotor.freeSpeedRadPerSec / turnGearRatio) / (2.0 * Math.PI);
    return turnMotor.nominalVoltageVolts / Math.max(1e-3, freeAzimuthRps);
  }

  /**
   * Returns the drive motor stator current (A) required to produce 1 Newton of longitudinal tire
   * force. Used when converting traction-limited wheel forces into {@code VelocityTorqueCurrentFOC}
   * feedforward amps.
   *
   * @return stator amps per Newton
   */
  public double statorAmpsPerNewton() {
    return wheelRadiusMeters / (driveMotor.KtNMPerAmp * driveGearRatio * driveEfficiency);
  }

  /**
   * Returns the longitudinal tire force (N) produced per amp of drive motor stator current. Used by
   * {@link GripEstimator} and {@link SwerveSetpointGenerator} to map measured current to force.
   *
   * @return Newtons per stator amp
   */
  public double newtonsPerStatorAmp() {
    return (driveMotor.KtNMPerAmp * driveGearRatio * driveEfficiency) / wheelRadiusMeters;
  }

  /**
   * Returns the effective drive motor winding resistance in ohms (floored at {@code 0.01 ohm} for
   * numerical safety).
   *
   * @return drive motor resistance in ohms
   */
  public double driveMotorResistanceOhms() {
    return Math.max(0.01, driveMotor.rOhms);
  }

  /**
   * Returns the average Euclidean distance from the chassis center to the four swerve modules, in
   * meters. Used to convert linear force capacity into rotational torque authority.
   *
   * @return mean module radius in meters
   */
  public double averageWheelRadiusMeters() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      Translation2d loc = moduleLocations[i];
      sum += TractionMath.norm(loc.getX(), loc.getY());
    }
    return sum * 0.25;
  }

  /**
   * Returns the smallest horizontal distance from {@code com} to the edges of the 4-module support
   * rectangle, in meters. Used by anti-tip limits to cap acceleration when the center of mass is
   * raised or offset toward one side.
   *
   * @param com current 3D center of mass in the robot frame, in meters
   * @return minimum support-polygon margin in meters (floored at {@code 0.05 m})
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
   * Returns the maximum longitudinal force (N) one drive wheel can produce at its current linear
   * speed and live battery voltage, respecting both the stator current limit and back-EMF headroom.
   * When braking ({@code accelerating == false}), back-EMF assists braking current so the full
   * stator limit is available.
   *
   * @param wheelSpeedMps current linear wheel speed in m/s
   * @param batteryVoltageV live battery voltage in volts
   * @param accelerating {@code true} if pushing in the direction of travel, {@code false} if
   *     braking
   * @return maximum achievable longitudinal wheel force in Newtons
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
   * Estimates the nonnegative battery supply current (A) drawn by one drive motor producing {@code
   * forceNewtons} at linear wheel speed {@code wheelSpeedMps}. Returns {@code 0} while braking or
   * regenerating.
   *
   * @param forceNewtons longitudinal wheel force in Newtons
   * @param wheelSpeedMps linear wheel speed in m/s
   * @param batteryVoltageV live battery voltage in volts
   * @return estimated supply current draw in amps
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

  /**
   * Starts a fluent builder for a {@link ChassisProfile}. Most robot code configures this through
   * {@code SwerveChassisConfig.builder()}; use directly when running standalone physics models or
   * tests.
   *
   * @return new profile builder
   */
  public static Builder builder() {
    return new Builder();
  }

  /** Fluent builder for {@link ChassisProfile}. */
  public static final class Builder {
    /** Creates a new builder initialized with generic 4-module FRC swerve defaults. */
    public Builder() {}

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

    /**
     * Sets total robot mass in kilograms (floored at {@code 5.0 kg}).
     *
     * @param massKg total mass including battery and bumpers, in kg
     * @return this builder for chaining
     */
    public Builder massKg(double massKg) {
      this.massKg = Math.max(5.0, massKg);
      return this;
    }

    /**
     * Sets rotational moment of inertia about Z in {@code kg*m^2} ({@code 0} auto-estimates from
     * mass and module span).
     *
     * @param moiKgM2 moment of inertia in {@code kg*m^2}
     * @return this builder for chaining
     */
    public Builder moiKgM2(double moiKgM2) {
      this.moiKgM2 = Math.max(0.0, moiKgM2);
      return this;
    }

    /**
     * Sets the four swerve module locations in the robot frame (FL, FR, BL, BR).
     *
     * @param locations four module positions in meters
     * @return this builder for chaining
     * @throws IllegalArgumentException if {@code locations.length != 4}
     */
    public Builder moduleLocations(Translation2d... locations) {
      Objects.requireNonNull(locations, "locations");
      if (locations.length != 4) {
        throw new IllegalArgumentException("Expected 4 swerve module locations");
      }
      this.moduleLocations = locations.clone();
      return this;
    }

    /**
     * Sets wheel outer diameter in meters.
     *
     * @param diameterMeters wheel diameter in meters
     * @return this builder for chaining
     */
    public Builder wheelDiameterMeters(double diameterMeters) {
      this.wheelRadiusMeters = Math.max(0.01, diameterMeters * 0.5);
      return this;
    }

    /**
     * Sets drive motor-to-wheel gear reduction ratio.
     *
     * @param ratio drive gear ratio
     * @return this builder for chaining
     */
    public Builder driveGearRatio(double ratio) {
      this.driveGearRatio = Math.max(0.5, ratio);
      return this;
    }

    /**
     * Sets steer motor-to-azimuth gear reduction ratio.
     *
     * @param ratio turn gear ratio
     * @return this builder for chaining
     */
    public Builder turnGearRatio(double ratio) {
      this.turnGearRatio = Math.max(0.5, ratio);
      return this;
    }

    /**
     * Sets assumed drive mechanical efficiency in {@code [0.5, 1.0]} (default {@code 0.90}).
     *
     * @param efficiency mechanical efficiency fraction
     * @return this builder for chaining
     */
    public Builder driveEfficiency(double efficiency) {
      this.driveEfficiency = MathUtil.clamp(efficiency, 0.5, 1.0);
      return this;
    }

    /**
     * Sets the WPILib {@link DCMotor} model for one drive motor.
     *
     * @param motor drive motor model
     * @return this builder for chaining
     */
    public Builder driveMotor(DCMotor motor) {
      this.driveMotor = Objects.requireNonNull(motor, "motor");
      return this;
    }

    /**
     * Sets the WPILib {@link DCMotor} model for one azimuth motor.
     *
     * @param motor turn motor model
     * @return this builder for chaining
     */
    public Builder turnMotor(DCMotor motor) {
      this.turnMotor = Objects.requireNonNull(motor, "motor");
      return this;
    }

    /**
     * Sets per-motor drive stator current limit in amps.
     *
     * @param amps stator current limit in amps
     * @return this builder for chaining
     */
    public Builder statorCurrentLimitAmps(double amps) {
      this.statorCurrentLimitAmps = Math.max(10.0, amps);
      return this;
    }

    /**
     * Sets per-motor drive supply current limit in amps.
     *
     * @param amps supply current limit in amps
     * @return this builder for chaining
     */
    public Builder supplyCurrentLimitAmps(double amps) {
      this.supplyCurrentLimitAmps = Math.max(10.0, amps);
      return this;
    }

    /**
     * Sets starting tire-carpet coefficient of friction ({@code mu}) before online adaptation.
     *
     * @param mu starting coefficient of friction in {@code [0.3, 2.0]}
     * @return this builder for chaining
     */
    public Builder defaultCoF(double mu) {
      this.defaultCoF = MathUtil.clamp(mu, 0.3, 2.0);
      return this;
    }

    /**
     * Overrides the maximum azimuth slew rate in rad/s (if unset, derived from turn motor and gear
     * ratio).
     *
     * @param radPerSec maximum steer rate in rad/s
     * @return this builder for chaining
     */
    public Builder maxAzimuthRadPerSec(double radPerSec) {
      this.maxAzimuthRadPerSec = Math.max(2.0, radPerSec);
      return this;
    }

    /**
     * Sets a fixed 3D center of mass in robot coordinates (+X forward, +Y left, +Z up).
     *
     * @param fixedCom fixed center of mass in meters
     * @return this builder for chaining
     */
    public Builder centerOfMass(Translation3d fixedCom) {
      Objects.requireNonNull(fixedCom, "fixedCom");
      this.centerOfMassSupplier = () -> fixedCom;
      return this;
    }

    /**
     * Sets a dynamic 3D center of mass supplier queried every loop (for elevating or articulating
     * superstructures).
     *
     * @param comSupplier supplier returning live center of mass in meters
     * @return this builder for chaining
     */
    public Builder centerOfMass(Supplier<Translation3d> comSupplier) {
      this.centerOfMassSupplier = Objects.requireNonNull(comSupplier, "comSupplier");
      return this;
    }

    /**
     * Builds the immutable {@link ChassisProfile}.
     *
     * @return finalized chassis profile
     */
    public ChassisProfile build() {
      return new ChassisProfile(this);
    }
  }
}
