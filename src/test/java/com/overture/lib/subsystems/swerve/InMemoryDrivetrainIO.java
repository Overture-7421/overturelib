// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.WheelTarget;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Shared in-memory {@link DrivetrainIO} test adapter replacing per-test handwritten fakes across
 * swerve orchestration, high-rate, command, characterization, and replay suites.
 */
final class InMemoryDrivetrainIO implements DrivetrainIO {
  final SwerveModulePosition[] positions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  final SwerveModuleState[] states = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };
  final double[] statorCurrentsA = new double[4];
  final double[] supplyCurrentsA = new double[4];
  final double[] driveVoltagesV = new double[4];
  final double[] turnVoltagesV = new double[4];
  final double[] turnVelocitiesRadPerSec = new double[4];
  final List<OdometrySample> queuedSamples = new ArrayList<>();

  Rotation2d yaw = Rotation2d.kZero;
  double gyroOmegaRadPerSec = 0.0;
  double pitchDegrees = 0.0;
  double rollDegrees = 0.0;
  Translation2d linearAccelRobot = new Translation2d();
  double batteryVoltageV = 12.2;

  private final SwerveDriveKinematics kinematics;
  private final boolean echoCommandsToStates;
  private final boolean echoFeedforwardToCurrents;
  private final double wheelRadiusRatio;

  private WheelTarget[] lastClosedLoopModules;
  private boolean lastLockX = false;
  private int closedLoopCalls = 0;
  private double lastDriveSysIdVolts = Double.NaN;
  private double lastTurnSysIdVolts = Double.NaN;
  private Boolean lastNeutralCoast = null;
  private double lastSupplyCurrentLimitAmps = Double.NaN;

  /** Creates a basic in-memory drivetrain I/O without kinematic echo. */
  InMemoryDrivetrainIO() {
    this(null, false, false, 1.0);
  }

  /**
   * Creates an in-memory drivetrain I/O that optionally echoes closed-loop commands into measured
   * states and supports kinematic integration via {@link #advance(double)}.
   */
  private InMemoryDrivetrainIO(
      SwerveDriveKinematics kinematics,
      boolean echoCommandsToStates,
      boolean echoFeedforwardToCurrents,
      double wheelRadiusRatio) {
    this.kinematics = kinematics;
    this.echoCommandsToStates = echoCommandsToStates;
    this.echoFeedforwardToCurrents = echoFeedforwardToCurrents;
    this.wheelRadiusRatio = wheelRadiusRatio;
  }

  /** Creates an in-memory I/O mirroring feedforward amps into measured stator/supply currents. */
  static InMemoryDrivetrainIO withFeedforwardCurrentEcho() {
    return new InMemoryDrivetrainIO(null, false, true, 1.0);
  }

  /**
   * Creates a kinematic-sim in-memory I/O that echoes commanded states and integrates via {@link
   * #advance}.
   */
  static InMemoryDrivetrainIO kinematic(SwerveChassisConfig config) {
    return kinematic(config, 1.0);
  }

  /**
   * Creates a kinematic-sim in-memory I/O with a scaled physical wheel radius ratio (e.g. tire
   * wear).
   */
  static InMemoryDrivetrainIO kinematic(SwerveChassisConfig config, double trueWheelRadiusRatio) {
    return new InMemoryDrivetrainIO(
        new SwerveDriveKinematics(config.profile.moduleLocations()),
        true,
        false,
        trueWheelRadiusRatio);
  }

  /** Sets uniform wheel distance and velocity (zero azimuth) across all four modules. */
  void setUniformStraightMotion(double distanceMeters, double velocityMps) {
    for (int i = 0; i < 4; i++) {
      positions[i] = new SwerveModulePosition(distanceMeters, Rotation2d.kZero);
      states[i] = new SwerveModuleState(velocityMps, Rotation2d.kZero);
    }
  }

  /** Integrates module distances and gyro yaw forward by {@code dtSeconds} from measured states. */
  void advance(double dtSeconds) {
    for (int i = 0; i < 4; i++) {
      positions[i] =
          new SwerveModulePosition(
              positions[i].distanceMeters + states[i].speedMetersPerSecond * dtSeconds,
              states[i].angle);
    }
    if (kinematics != null) {
      double trueOmega =
          kinematics.toChassisSpeeds(states).omegaRadiansPerSecond * wheelRadiusRatio;
      gyroOmegaRadPerSec = trueOmega;
      yaw = yaw.plus(Rotation2d.fromRadians(trueOmega * dtSeconds));
    }
  }

  @Override
  public void readInputs(Inputs out) {
    out.odometrySamples.clear();
    out.odometrySamples.addAll(queuedSamples);
    queuedSamples.clear();
    for (int i = 0; i < 4; i++) {
      out.modulePositions[i].distanceMeters = positions[i].distanceMeters;
      out.modulePositions[i].angle = positions[i].angle;
      out.moduleStates[i].speedMetersPerSecond = states[i].speedMetersPerSecond;
      out.moduleStates[i].angle = states[i].angle;
      double ffAmps =
          (echoFeedforwardToCurrents && lastClosedLoopModules != null)
              ? lastClosedLoopModules[i].feedforwardStatorAmps()
              : 0.0;
      out.driveStatorCurrentsA[i] = echoFeedforwardToCurrents ? ffAmps : statorCurrentsA[i];
      out.driveSupplyCurrentsA[i] =
          echoFeedforwardToCurrents ? Math.abs(ffAmps) * 0.25 : supplyCurrentsA[i];
      out.driveVoltagesV[i] = driveVoltagesV[i];
      out.turnVoltagesV[i] =
          Double.isFinite(lastTurnSysIdVolts) ? lastTurnSysIdVolts : turnVoltagesV[i];
      out.turnVelocitiesRadPerSec[i] = turnVelocitiesRadPerSec[i];
      out.driveClosedLoopFeedForward[i] = ffAmps;
      out.usesTorqueCurrentControl[i] = true;
    }
    out.yaw = yaw;
    out.gyroOmegaRadPerSec =
        (kinematics != null && wheelRadiusRatio != 1.0)
            ? kinematics.toChassisSpeeds(states).omegaRadiansPerSecond * wheelRadiusRatio
            : gyroOmegaRadPerSec;
    out.pitchDegrees = pitchDegrees;
    out.rollDegrees = rollDegrees;
    out.linearAccelRobot = linearAccelRobot;
    out.batteryVoltageV = batteryVoltageV;
  }

  @Override
  public int drainHighRateSamples(List<OdometrySample> out) {
    int count = queuedSamples.size();
    out.addAll(queuedSamples);
    queuedSamples.clear();
    return count;
  }

  @Override
  public void applyOutput(DrivetrainCommand command) {
    if (command instanceof DrivetrainCommand.ClosedLoop cl) {
      lastClosedLoopModules = Arrays.copyOf(cl.modules(), cl.modules().length);
      lastLockX = cl.lockX();
      closedLoopCalls++;
      if (echoCommandsToStates) {
        for (int i = 0; i < 4; i++) {
          SwerveModuleState target = cl.modules()[i].targetState();
          states[i] = new SwerveModuleState(target.speedMetersPerSecond, target.angle);
        }
      }
    } else if (command instanceof DrivetrainCommand.DriveSysId drive) {
      lastDriveSysIdVolts = drive.volts();
    } else if (command instanceof DrivetrainCommand.TurnSysId turn) {
      lastTurnSysIdVolts = turn.volts();
    }
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    lastNeutralCoast = coast;
  }

  @Override
  public void setDriveSupplyCurrentLimit(double perMotorAmps) {
    lastSupplyCurrentLimitAmps = perMotorAmps;
  }

  int closedLoopCalls() {
    return closedLoopCalls;
  }

  WheelTarget[] lastClosedLoopModules() {
    return lastClosedLoopModules;
  }

  SwerveModuleState[] lastTargetStates() {
    SwerveModuleState[] out = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      out[i] = lastClosedLoopModules[i].targetState();
    }
    return out;
  }

  ChassisSpeeds lastCommandedChassisSpeeds(SwerveChassisConfig config) {
    return new SwerveDriveKinematics(config.profile.moduleLocations())
        .toChassisSpeeds(lastTargetStates());
  }

  boolean lastLockX() {
    return lastLockX;
  }

  double lastDriveSysIdVolts() {
    return lastDriveSysIdVolts;
  }

  double lastTurnSysIdVolts() {
    return lastTurnSysIdVolts;
  }

  Boolean lastNeutralCoast() {
    return lastNeutralCoast;
  }

  double lastSupplyCurrentLimitAmps() {
    return lastSupplyCurrentLimitAmps;
  }
}
