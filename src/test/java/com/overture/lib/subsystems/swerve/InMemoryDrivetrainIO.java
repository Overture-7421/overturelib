// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.subsystems.swerve.DrivetrainCommand.DriveCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.TurnCommand;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;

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
  final SwerveModuleVelocity[] states = {
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity()
  };
  final double[] statorCurrentsA = new double[4];
  final double[] supplyCurrentsA = new double[4];
  final double[] driveVoltagesV = new double[4];
  final double[] turnVoltagesV = new double[4];
  final double[] turnVelocitiesRadPerSec = new double[4];
  final List<OdometrySample> queuedSamples = new ArrayList<>();

  Rotation2d yaw = Rotation2d.ZERO;
  double gyroOmegaRadPerSec = 0.0;
  double pitchDegrees = 0.0;
  double rollDegrees = 0.0;
  Translation2d linearAccelRobot = new Translation2d();
  double batteryVoltageV = 12.2;

  private final SwerveDriveKinematics kinematics;
  private final boolean echoCommandsToStates;
  private final boolean echoFeedforwardToCurrents;
  private final double wheelRadiusRatio;
  private final double wheelCircumferenceM;

  private ModuleActuatorCommand[] lastActuatorCommands;
  private final SwerveModuleVelocity[] lastTargetStates = {
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity()
  };
  private int closedLoopCalls = 0;
  private double lastDriveSysIdVolts = Double.NaN;
  private double lastTurnSysIdVolts = Double.NaN;
  private Boolean lastNeutralCoast = null;
  private double lastSupplyCurrentLimitAmps = Double.NaN;

  /** Creates a basic in-memory drivetrain I/O without kinematic echo. */
  InMemoryDrivetrainIO() {
    this(null, false, false, 1.0, Math.PI * UnitConversions.inchesToMeters(4.0));
  }

  /**
   * Creates an in-memory drivetrain I/O that optionally echoes closed-loop commands into measured
   * states and supports kinematic integration via {@link #advance(double)}.
   */
  private InMemoryDrivetrainIO(
      SwerveDriveKinematics kinematics,
      boolean echoCommandsToStates,
      boolean echoFeedforwardToCurrents,
      double wheelRadiusRatio,
      double wheelCircumferenceM) {
    this.kinematics = kinematics;
    this.echoCommandsToStates = echoCommandsToStates;
    this.echoFeedforwardToCurrents = echoFeedforwardToCurrents;
    this.wheelRadiusRatio = wheelRadiusRatio;
    this.wheelCircumferenceM = wheelCircumferenceM;
  }

  /** Creates an in-memory I/O mirroring feedforward amps into measured stator/supply currents. */
  static InMemoryDrivetrainIO withFeedforwardCurrentEcho() {
    return new InMemoryDrivetrainIO(
        null, false, true, 1.0, Math.PI * UnitConversions.inchesToMeters(4.0));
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
        trueWheelRadiusRatio,
        Math.PI * config.frontLeft.wheelDiameterMeters());
  }

  /** Sets uniform wheel distance and velocity (zero azimuth) across all four modules. */
  void setUniformStraightMotion(double distanceMeters, double velocityMps) {
    for (int i = 0; i < 4; i++) {
      positions[i] = new SwerveModulePosition(distanceMeters, Rotation2d.ZERO);
      states[i] = new SwerveModuleVelocity(velocityMps, Rotation2d.ZERO);
    }
  }

  /** Integrates module distances and gyro yaw forward by {@code dtSeconds} from measured states. */
  void advance(double dtSeconds) {
    for (int i = 0; i < 4; i++) {
      positions[i] =
          new SwerveModulePosition(
              positions[i].distance + states[i].velocity * dtSeconds, states[i].angle);
    }
    if (kinematics != null) {
      double trueOmega = kinematics.toChassisVelocities(states).omega * wheelRadiusRatio;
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
      out.modulePositions[i].distance = positions[i].distance;
      out.modulePositions[i].angle = positions[i].angle;
      out.moduleStates[i].velocity = states[i].velocity;
      out.moduleStates[i].angle = states[i].angle;
      double ffAmps =
          (echoFeedforwardToCurrents
                  && lastActuatorCommands != null
                  && lastActuatorCommands[i].drive()
                      instanceof DriveCommand.VelocityTorqueCurrent vtc)
              ? vtc.feedForwardAmps()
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
            ? kinematics.toChassisVelocities(states).omega * wheelRadiusRatio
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
    ModuleActuatorCommand[] mods = command.modules();
    if (mods[0].turn() instanceof TurnCommand.OpenLoopVoltage tv) {
      lastTurnSysIdVolts = tv.volts();
    } else if (mods[0].drive() instanceof DriveCommand.OpenLoopVoltage dv) {
      lastDriveSysIdVolts = dv.volts();
    } else {
      lastActuatorCommands = Arrays.copyOf(mods, mods.length);
      closedLoopCalls++;
      for (int i = 0; i < 4; i++) {
        Rotation2d angle =
            switch (mods[i].turn()) {
              case TurnCommand.Position tp -> Rotation2d.fromRotations(tp.targetRotations());
              case TurnCommand.ZeroVolts ignored -> states[i].angle;
              case TurnCommand.OpenLoopVoltage ignored -> states[i].angle;
            };
        double speedMps =
            switch (mods[i].drive()) {
              case DriveCommand.VelocityTorqueCurrent vtc -> vtc.wheelRps() * wheelCircumferenceM;
              case DriveCommand.VelocityVoltage vv -> vv.wheelRps() * wheelCircumferenceM;
              case DriveCommand.IdleBrake ignored -> 0.0;
              case DriveCommand.OpenLoopVoltage ignored -> 0.0;
            };
        lastTargetStates[i] = new SwerveModuleVelocity(speedMps, angle);
        if (echoCommandsToStates) {
          states[i] = new SwerveModuleVelocity(speedMps, angle);
        }
      }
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

  ModuleActuatorCommand[] lastActuatorCommands() {
    return lastActuatorCommands;
  }

  SwerveModuleVelocity[] lastTargetStates() {
    return Arrays.copyOf(lastTargetStates, lastTargetStates.length);
  }

  ChassisVelocities lastCommandedChassisSpeeds(SwerveChassisConfig config) {
    return new SwerveDriveKinematics(config.profile.moduleLocations())
        .toChassisVelocities(lastTargetStates());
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
