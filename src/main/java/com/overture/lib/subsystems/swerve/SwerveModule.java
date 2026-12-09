// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * A single swerve module translating between physical robot/wheel units and {@link SwerveModuleIO},
 * applying azimuth optimization, cubic cosine scaling, turn deadband, standstill 0 V brake, and
 * FOC/voltage mode selection.
 *
 * <p>Owned by {@link PhoenixDrivetrainIO} behind the {@link DrivetrainIO} seam. All device configs
 * are resolved once in {@link SwerveChassisConfig} and hardware calls go through {@link
 * SwerveModuleIO}.
 */
final class SwerveModule {
  /** Pure-Java conditioned actuator outputs testable without Phoenix hardware natives. */
  record ConditionedCommand(
      SwerveModuleState targetState,
      double azimuthVelocityRps,
      boolean holdTurnZeroVolts,
      boolean idleDriveAtRest,
      double signedScale,
      double effectiveFeedforwardAmps,
      double effectiveFeedforwardVolts,
      double effectiveFeedforwardAccelMps2) {}

  private final ResolvedModuleConfig config;
  private final SwerveModuleIO io;
  private final SwerveModuleIO.Inputs inputs = new SwerveModuleIO.Inputs();
  private final double wheelCircumferenceMeters;
  private final boolean useTorqueCurrentControl;
  private final boolean hasDriveSlot0KA;

  private final SwerveModuleState latestState = new SwerveModuleState();
  private final SwerveModulePosition latestPosition = new SwerveModulePosition();

  /**
   * Constructs a swerve module backed by real Phoenix 6 hardware via {@link PhoenixSwerveModuleIO}.
   */
  SwerveModule(ResolvedModuleConfig config) {
    this(config, new PhoenixSwerveModuleIO(Objects.requireNonNull(config, "config")));
  }

  /** Constructs a swerve module backed by an injected {@link SwerveModuleIO} seam. */
  SwerveModule(ResolvedModuleConfig config, SwerveModuleIO io) {
    this.config = Objects.requireNonNull(config, "config");
    this.io = Objects.requireNonNull(io, "io");
    this.wheelCircumferenceMeters = Math.PI * config.wheelDiameterMeters();
    this.useTorqueCurrentControl = config.useTorqueCurrentControl();
    this.hasDriveSlot0KA = config.driveMotorConfigInternal().Slot0.kA > 0.0;

    readInputs();
  }

  /**
   * Optimizes azimuth angle, applies cubic cosine velocity scaling, detects idle turn deadband and
   * standstill 0 V drive brake, and scales feedforward signs when azimuth flips by 180 degrees.
   */
  static ConditionedCommand conditionCommand(
      ModuleCommand command,
      SwerveModuleState measuredState,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    SwerveModuleState cmd =
        new SwerveModuleState(
            command.targetState().speedMetersPerSecond, command.targetState().angle);
    cmd.optimize(measuredState.angle);
    double cosErr = Math.max(0.0, cmd.angle.minus(measuredState.angle).getCos());
    double cosScale = cosErr * cosErr * cosErr;
    cmd.speedMetersPerSecond *= cosScale;

    boolean flipped = wasAngleFlipped(command.targetState().angle, cmd.angle);
    double signedScale = (flipped ? -1.0 : 1.0) * cosScale;

    double azimuthVelRps = command.azimuthVelocityRadPerSec() / (2.0 * Math.PI);
    double azimuthErrorDeg = Math.abs(cmd.angle.minus(measuredState.angle).getDegrees());
    boolean holdTurnZeroVolts =
        !forceAngle
            && azimuthErrorDeg <= turnDeadbandDegrees
            && Math.abs(cmd.speedMetersPerSecond) < 0.05
            && Math.abs(azimuthVelRps) < 0.02;

    double effFfAmps = signedScale * command.feedforwardStatorAmps();
    boolean idleDriveAtRest =
        Math.abs(cmd.speedMetersPerSecond) < 0.03
            && Math.abs(measuredState.speedMetersPerSecond) < 0.06
            && Math.abs(effFfAmps) < 2.0;

    return new ConditionedCommand(
        cmd,
        azimuthVelRps,
        holdTurnZeroVolts,
        idleDriveAtRest,
        signedScale,
        effFfAmps,
        signedScale * command.feedforwardVolts(),
        signedScale * command.wheelAccelMps2());
  }

  /** Returns whether azimuth optimization reversed the wheel direction by more than 90 degrees. */
  static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  /**
   * Conditions and dispatches one closed-loop {@link ModuleCommand} across {@link SwerveModuleIO}.
   */
  void setCommand(ModuleCommand command, boolean forceAngleAndBrake) {
    ConditionedCommand cond =
        conditionCommand(command, latestState, config.turnDeadbandDegrees(), forceAngleAndBrake);

    if (cond.holdTurnZeroVolts()) {
      io.setTurnZeroVolts();
    } else {
      io.setTurnPosition(
          cond.targetState().angle.getRotations(), cond.azimuthVelocityRps(), config.useFOCTurn());
    }

    if (cond.idleDriveAtRest()) {
      io.setDriveIdleBrake();
      return;
    }

    double wheelRps = cond.targetState().speedMetersPerSecond / wheelCircumferenceMeters;
    if (useTorqueCurrentControl) {
      io.setDriveVelocityTorqueCurrent(wheelRps, cond.effectiveFeedforwardAmps());
    } else {
      double wheelAccelRps2 =
          hasDriveSlot0KA ? cond.effectiveFeedforwardAccelMps2() / wheelCircumferenceMeters : 0.0;
      io.setDriveVelocityVoltage(
          wheelRps,
          wheelAccelRps2,
          cond.effectiveFeedforwardVolts(),
          config.useFOCDrive(),
          forceAngleAndBrake);
    }
  }

  /** Locks this module straight forward (0 deg) and commands open-loop drive {@code volts}. */
  void setVoltageDriveStraight(double volts) {
    io.setTurnPosition(0.0, 0.0, config.useFOCTurn());
    io.setDriveVoltage(volts, config.useFOCDrive());
  }

  /** Commands open-loop steer {@code volts} with the drive motor held at idle brake. */
  void setVoltageTurn(double volts) {
    io.setTurnVoltage(volts, config.useFOCTurn());
  }

  /** Returns Phoenix status signals to include in batched CAN bus refreshes. */
  BaseStatusSignal[] getInputSignals() {
    return io.getInputSignals();
  }

  /** Returns high-rate odometry-only Phoenix status signals for {@link OdometrySampler}. */
  BaseStatusSignal[] getOdometrySignals() {
    return io.getOdometrySignals();
  }

  /** Returns average latency of this module's high-rate odometry signals, in seconds. */
  double getOdometryLatencySeconds() {
    return io.getOdometryLatencySeconds();
  }

  /**
   * Builds a fresh coupling-compensated {@link SwerveModulePosition} from cached odometry signals
   * without mutating the main-loop {@code inputs} scratch buffer.
   *
   * @param scratch reusable buffer of length 2 or 4 populated with raw rotations and velocities
   * @return freshly allocated wheel position (meters, radians)
   */
  SwerveModulePosition snapshotOdometryPosition(double[] scratch) {
    io.readOdometryRotations(scratch);
    double wheelRot =
        DriveSteerCouplingMath.uncoupledWheelRotations(
            scratch[0], scratch[1], config.couplingGearRatio(), config.driveGearRatio());
    return new SwerveModulePosition(
        wheelRot * wheelCircumferenceMeters, Rotation2d.fromRotations(scratch[1]));
  }

  /**
   * Builds a fresh coupling-compensated {@link SwerveModuleState} from the 4-element {@code
   * scratch} buffer already populated by {@link #snapshotOdometryPosition(double[])}.
   *
   * @param scratch 4-element buffer containing {@code [driveRot, turnRot, driveRps, turnRps]}
   * @return freshly allocated wheel velocity (m/s, radians)
   */
  SwerveModuleState snapshotOdometryState(double[] scratch) {
    double wheelRps =
        DriveSteerCouplingMath.uncoupledWheelRps(
            scratch[2], scratch[3], config.couplingGearRatio(), config.driveGearRatio());
    return new SwerveModuleState(
        wheelRps * wheelCircumferenceMeters, Rotation2d.fromRotations(scratch[1]));
  }

  /** Returns the CAN bus handle this module's devices reside on. */
  CANBus getCanBus() {
    return config.canBus();
  }

  /** Returns the human-readable corner display name. */
  String getName() {
    return config.moduleName();
  }

  /** Returns {@code true} when closed-loop drive control uses 1 kHz TorqueCurrentFOC. */
  boolean usesTorqueCurrentControl() {
    return useTorqueCurrentControl;
  }

  /**
   * Reads raw motor/encoder rotations from {@link SwerveModuleIO} and converts to meters and m/s.
   */
  void readInputs() {
    io.readInputs(inputs);
    Rotation2d angle = Rotation2d.fromRotations(inputs.turnAngleRotations);
    double wheelPosRot =
        DriveSteerCouplingMath.uncoupledWheelRotations(
            inputs.drivePositionRotations,
            inputs.turnAngleRotations,
            config.couplingGearRatio(),
            config.driveGearRatio());
    double wheelVelRps =
        DriveSteerCouplingMath.uncoupledWheelRps(
            inputs.driveVelocityRps,
            inputs.turnVelocityRps,
            config.couplingGearRatio(),
            config.driveGearRatio());
    latestState.speedMetersPerSecond = wheelVelRps * wheelCircumferenceMeters;
    latestState.angle = angle;
    latestPosition.distanceMeters = wheelPosRot * wheelCircumferenceMeters;
    latestPosition.angle = angle;
  }

  /** Copies this module's latest linear wheel distance (m) and steer angle into {@code out}. */
  void copyPositionInto(SwerveModulePosition out) {
    out.distanceMeters = latestPosition.distanceMeters;
    out.angle = latestPosition.angle;
  }

  /** Copies this module's latest linear wheel speed (m/s) and steer angle into {@code out}. */
  void copyStateInto(SwerveModuleState out) {
    out.speedMetersPerSecond = latestState.speedMetersPerSecond;
    out.angle = latestState.angle;
  }

  /** Returns the latest measured drive motor voltage, in volts. */
  double getVoltageDrive() {
    return inputs.driveVoltageV;
  }

  /** Returns the latest measured turn motor voltage, in volts. */
  double getVoltageTurn() {
    return inputs.turnVoltageV;
  }

  /** Returns the latest measured steer angular velocity, in rad/s. */
  double getTurnVelocityRadPerSec() {
    return inputs.turnVelocityRps * 2.0 * Math.PI;
  }

  /** Returns the latest closed-loop drive feedforward (amps in FOC, volts in voltage mode). */
  double getClosedLoopFeedForward() {
    return inputs.driveFeedForward;
  }

  /** Returns the latest measured drive motor stator current, in amps. */
  double getDriveStatorCurrentAmps() {
    return inputs.driveStatorCurrentA;
  }

  /** Returns the latest measured drive motor supply current, in amps. */
  double getDriveSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentA;
  }

  /** Returns the latest measured drive motor temperature in degrees Celsius, or {@code NaN}. */
  double getDriveTempCelsius() {
    return inputs.driveTempC;
  }

  /** Returns the latest measured turn motor temperature in degrees Celsius, or {@code NaN}. */
  double getTurnTempCelsius() {
    return inputs.turnTempC;
  }

  /** Applies Coast ({@code true}) or Brake ({@code false}) neutral mode to this module's motors. */
  void setNeutralCoast(boolean coast) {
    io.setNeutralCoast(coast);
  }

  /** Dynamically applies a new hardware supply-current limit to this module's drive motor. */
  void setDriveSupplyCurrentLimit(double amps) {
    io.setDriveSupplyCurrentLimit(amps);
  }

  /** Updates Driver Station disconnection alerts for this module's motors and encoder. */
  void updateConnectionAlerts() {
    io.updateConnectionAlerts();
  }
}
