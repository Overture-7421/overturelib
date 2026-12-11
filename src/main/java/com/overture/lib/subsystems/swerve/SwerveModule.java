// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.WheelTarget;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.DriveCommand;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.SwerveModuleIO.TurnCommand;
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
  private static final double kIdleDriveSpeedMps = 0.03;
  private static final double kAntiCommutatorVelocityRps = 2.0;
  private static final double kAntiCommutatorMinErrorRad = Math.toRadians(60.0);
  private static final TurnCommand kTurnZeroVolts = new TurnCommand.ZeroVolts();
  private static final DriveCommand kDriveIdleBrake = new DriveCommand.IdleBrake();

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
  private volatile SwerveModuleState latestStateSnapshot = new SwerveModuleState();
  private volatile double latestTurnVelocityRps;

  /** Constructs a swerve module backed by an injected {@link SwerveModuleIO} seam. */
  SwerveModule(ResolvedModuleConfig config, SwerveModuleIO io) {
    this.config = Objects.requireNonNull(config, "config");
    this.io = Objects.requireNonNull(io, "io");
    this.wheelCircumferenceMeters = Math.PI * config.wheelDiameterMeters();
    this.useTorqueCurrentControl = config.useTorqueCurrentControl();
    this.hasDriveSlot0KA = config.driveSlot0KA() > 0.0;

    readInputs();
  }

  /**
   * Optimizes azimuth angle, applies cubic cosine velocity scaling, detects idle turn deadband and
   * standstill 0 V drive brake, and scales feedforward signs when azimuth flips by 180 degrees.
   */
  static ConditionedCommand conditionCommand(
      WheelTarget command,
      SwerveModuleState measuredState,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    return conditionCommand(command, measuredState, 0.0, turnDeadbandDegrees, forceAngle);
  }

  /**
   * Optimizes azimuth angle with spin-opposing anti-commutator lead (preventing high-speed steer
   * overshoot past +/-90 deg from latching into a runaway 180-deg flip cycle), applies cubic cosine
   * velocity scaling against true wheel alignment, and resolves idle deadband and feedforward sign.
   */
  static ConditionedCommand conditionCommand(
      WheelTarget command,
      SwerveModuleState measuredState,
      double measuredTurnVelocityRps,
      double turnDeadbandDegrees,
      boolean forceAngle) {
    SwerveModuleState cmd =
        new SwerveModuleState(
            command.targetState().speedMetersPerSecond, command.targetState().angle);
    cmd.optimize(measuredState.angle);
    cmd = guardAgainstCommutatorSpin(cmd, measuredState.angle, measuredTurnVelocityRps);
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
        Math.abs(cmd.speedMetersPerSecond) < kIdleDriveSpeedMps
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

  /**
   * Prevents a rapidly spinning wheel that overshoots +/-90 deg from flipping into the pole ahead
   * in its spin direction (which would commutate the steer motor into a sustained runaway spin).
   */
  private static SwerveModuleState guardAgainstCommutatorSpin(
      SwerveModuleState optimized, Rotation2d measuredAngle, double measuredTurnVelocityRps) {
    if (!Double.isFinite(measuredTurnVelocityRps)
        || Math.abs(measuredTurnVelocityRps) < kAntiCommutatorVelocityRps) {
      return optimized;
    }
    double errRad = optimized.angle.minus(measuredAngle).getRadians();
    if (Math.abs(errRad) > kAntiCommutatorMinErrorRad && errRad * measuredTurnVelocityRps > 0.0) {
      return new SwerveModuleState(
          -optimized.speedMetersPerSecond, optimized.angle.rotateBy(Rotation2d.k180deg));
    }
    return optimized;
  }

  /** Returns whether azimuth optimization reversed the wheel direction by more than 90 degrees. */
  static boolean wasAngleFlipped(Rotation2d originalAngle, Rotation2d optimizedAngle) {
    return Math.abs(optimizedAngle.minus(originalAngle).getRadians()) > Math.PI / 2.0;
  }

  /**
   * Conditions and dispatches one closed-loop {@link WheelTarget} across {@link SwerveModuleIO}.
   */
  void setCommand(WheelTarget command, boolean forceAngleAndBrake) {
    ConditionedCommand cond =
        conditionCommand(
            command,
            latestStateSnapshot,
            latestTurnVelocityRps,
            config.turnDeadbandDegrees(),
            forceAngleAndBrake);
    TurnCommand turn =
        cond.holdTurnZeroVolts()
            ? kTurnZeroVolts
            : new TurnCommand.Position(
                cond.targetState().angle.getRotations(),
                cond.azimuthVelocityRps(),
                config.useFOCTurn());
    DriveCommand drive = resolveDriveCommand(cond, forceAngleAndBrake);
    io.applyCommand(new ModuleActuatorCommand(turn, drive));
  }

  /** Selects standstill brake, TorqueCurrentFOC, or VoltageVelocity drive actuator command. */
  private DriveCommand resolveDriveCommand(ConditionedCommand cond, boolean forceAngleAndBrake) {
    double targetWheelRps = cond.targetState().speedMetersPerSecond / wheelCircumferenceMeters;
    double coupledWheelRps =
        DriveSteerCouplingMath.coupledWheelRps(
            targetWheelRps,
            latestTurnVelocityRps,
            config.couplingGearRatio(),
            config.driveGearRatio());
    if (cond.idleDriveAtRest()
        && Math.abs(coupledWheelRps * wheelCircumferenceMeters) < kIdleDriveSpeedMps) {
      return kDriveIdleBrake;
    }
    if (useTorqueCurrentControl) {
      return new DriveCommand.VelocityTorqueCurrent(
          coupledWheelRps, cond.effectiveFeedforwardAmps());
    }
    double wheelAccelRps2 =
        hasDriveSlot0KA ? cond.effectiveFeedforwardAccelMps2() / wheelCircumferenceMeters : 0.0;
    return new DriveCommand.VelocityVoltage(
        coupledWheelRps,
        wheelAccelRps2,
        cond.effectiveFeedforwardVolts(),
        config.useFOCDrive(),
        forceAngleAndBrake);
  }

  /** Locks this module straight forward (0 deg) and commands open-loop drive {@code volts}. */
  void setVoltageDriveStraight(double volts) {
    io.applyCommand(
        new ModuleActuatorCommand(
            new TurnCommand.Position(0.0, 0.0, config.useFOCTurn()),
            new DriveCommand.OpenLoopVoltage(volts, config.useFOCDrive())));
  }

  /** Commands open-loop steer {@code volts} with the drive motor held at zero volts. */
  void setVoltageTurn(double volts) {
    io.applyCommand(
        new ModuleActuatorCommand(
            new TurnCommand.OpenLoopVoltage(volts, config.useFOCTurn()),
            new DriveCommand.OpenLoopVoltage(0.0, false)));
  }

  /**
   * Builds a fresh coupling-compensated {@link SwerveModulePosition} from raw encoder rotations
   * already populated into {@code scratch}.
   *
   * @param scratch buffer containing {@code [driveRotations, turnRotations, ...]}
   * @return freshly allocated wheel position (meters, radians)
   */
  SwerveModulePosition uncoupledPositionFromRaw(double[] scratch) {
    double wheelRot =
        DriveSteerCouplingMath.uncoupledWheelRotations(
            scratch[0], scratch[1], config.couplingGearRatio(), config.driveGearRatio());
    return new SwerveModulePosition(
        wheelRot * wheelCircumferenceMeters, Rotation2d.fromRotations(scratch[1]));
  }

  /**
   * Builds a fresh coupling-compensated {@link SwerveModuleState} from raw encoder velocities
   * already populated into {@code scratch}.
   *
   * @param scratch 4-element buffer containing {@code [driveRot, turnRot, driveRps, turnRps]}
   * @return freshly allocated wheel velocity (m/s, radians)
   */
  SwerveModuleState uncoupledStateFromRaw(double[] scratch) {
    double wheelRps =
        DriveSteerCouplingMath.uncoupledWheelRps(
            scratch[2], scratch[3], config.couplingGearRatio(), config.driveGearRatio());
    return new SwerveModuleState(
        wheelRps * wheelCircumferenceMeters, Rotation2d.fromRotations(scratch[1]));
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
   * Updates the cached measured module velocity, azimuth angle, and steer angular velocity from the
   * high-rate odometry thread so 100 Hz mid-tick drive and azimuth commands always optimize against
   * fresh 250 Hz measurements even if the 50 Hz main loop stalls.
   *
   * @param measuredState fresh uncoupled module velocity and steer angle
   * @param turnVelocityRps measured steer azimuth angular velocity, in rotations per second
   */
  void updateMeasuredState(SwerveModuleState measuredState, double turnVelocityRps) {
    if (measuredState != null && measuredState.angle != null) {
      latestStateSnapshot = measuredState;
    }
    if (Double.isFinite(turnVelocityRps)) {
      latestTurnVelocityRps = turnVelocityRps;
    }
  }

  /**
   * Reads raw motor/encoder rotations from {@link SwerveModuleIO} and converts to meters and m/s.
   */
  void readInputs() {
    io.readInputs(inputs);
    if (Double.isFinite(inputs.turnVelocityRps)) {
      latestTurnVelocityRps = inputs.turnVelocityRps;
    }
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
    double wheelVelMps = wheelVelRps * wheelCircumferenceMeters;
    latestState.speedMetersPerSecond = wheelVelMps;
    latestState.angle = angle;
    latestStateSnapshot = new SwerveModuleState(wheelVelMps, angle);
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
