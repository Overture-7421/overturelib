// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.stream.Stream;

/**
 * Production Phoenix 6 adapter for {@link DrivetrainIO} (four {@link SwerveModule}s, Pigeon 2, and
 * a 250 Hz {@link OdometrySampler}).
 */
final class PhoenixDrivetrainIO implements DrivetrainIO {
  private static final double kWaitTimeoutSeconds = 2.0 / OdometrySampler.kDefaultRateHz;

  private final SwerveModule[] modules;
  private final OverPigeon pigeon;
  private final BaseStatusSignal[][] signalGroups;
  private final BaseStatusSignal[][] odometryGroups;
  private final OdometryQueue odometryQueue = new OdometryQueue();
  private final OdometrySampler odometrySampler;
  private final ExecutorService asyncConfigExecutor =
      Executors.newSingleThreadExecutor(
          r -> {
            Thread t = new Thread(r, "OvertureSwerveAsyncConfig");
            t.setDaemon(true);
            return t;
          });
  private final Object signalLock = new Object();
  private final double[] samplerRotScratch = new double[4];
  private final double[] latencyScratch = new double[4];

  /** Constructs hardware swerve modules, Pigeon 2, signal groups, and starts high-rate sampling. */
  PhoenixDrivetrainIO(SwerveChassisConfig config) {
    this.pigeon =
        config.pigeon != null ? config.pigeon : new OverPigeon(config.pigeonId, config.canBus);
    this.modules =
        new SwerveModule[] {
          new SwerveModule(config.frontLeft),
          new SwerveModule(config.frontRight),
          new SwerveModule(config.backLeft),
          new SwerveModule(config.backRight)
        };
    boolean singleBus = sharesSingleCanBus(this.modules, this.pigeon);
    boolean canFd = singleBus && config.canBus.isNetworkFD();
    double samplerHz = (canFd && RobotBase.isReal()) ? OdometrySampler.kDefaultRateHz : 200.0;
    this.signalGroups = buildSignalGroups(this.modules, this.pigeon, singleBus);
    this.odometryGroups = buildOdometryGroups(this.modules, this.pigeon, singleBus);
    this.odometrySampler =
        new OdometrySampler(
            this::waitOdometrySignals,
            this::refreshOdometrySignals,
            this::captureOdometrySample,
            odometryQueue,
            samplerHz);
    this.odometrySampler.start(canFd);
  }

  /** Returns {@code true} when all four modules and the Pigeon share a single CAN bus. */
  private static boolean sharesSingleCanBus(SwerveModule[] mods, OverPigeon pigeon) {
    for (int i = 1; i < mods.length; i++) {
      if (!mods[i].getCanBus().equals(mods[0].getCanBus())) {
        return false;
      }
    }
    return pigeon.getCanBus().equals(mods[0].getCanBus());
  }

  /** Groups all control/telemetry signals into one array when devices share one CAN bus. */
  private static BaseStatusSignal[][] buildSignalGroups(
      SwerveModule[] mods, OverPigeon pigeon, boolean oneBus) {
    if (oneBus) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(mods).flatMap(m -> Arrays.stream(m.getInputSignals())),
                  Arrays.stream(pigeon.getChassisSignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[mods.length + 1][];
    for (int i = 0; i < mods.length; i++) {
      groups[i] = mods[i].getInputSignals();
    }
    groups[mods.length] = pigeon.getChassisSignals();
    return groups;
  }

  /**
   * Groups high-rate odometry signals (4 modules + Pigeon yaw/omega) for {@link OdometrySampler}.
   */
  private static BaseStatusSignal[][] buildOdometryGroups(
      SwerveModule[] mods, OverPigeon pigeon, boolean oneBus) {
    if (oneBus) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(mods).flatMap(m -> Arrays.stream(m.getOdometrySignals())),
                  Arrays.stream(pigeon.getOdometrySignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[mods.length + 1][];
    for (int i = 0; i < mods.length; i++) {
      groups[i] = mods[i].getOdometrySignals();
    }
    groups[mods.length] = pigeon.getOdometrySignals();
    return groups;
  }

  /** Blocks on CANivore Timesync frames for high-rate real-hardware sampling. */
  private void waitOdometrySignals() {
    if (odometryGroups.length == 1) {
      BaseStatusSignal.waitForAll(kWaitTimeoutSeconds, odometryGroups[0]);
    } else {
      refreshOdometrySignals();
    }
  }

  /** Non-blocking refresh of all high-rate odometry signals under {@link #signalLock}. */
  private void refreshOdometrySignals() {
    synchronized (signalLock) {
      for (BaseStatusSignal[] group : odometryGroups) {
        BaseStatusSignal.refreshAll(group);
      }
    }
  }

  /**
   * Captures one latency-compensated immutable {@link OdometrySample} under {@link #signalLock}.
   */
  private OdometrySample captureOdometrySample() {
    synchronized (signalLock) {
      SwerveModulePosition[] positions = new SwerveModulePosition[4];
      SwerveModuleState[] states = new SwerveModuleState[4];
      for (int i = 0; i < 4; i++) {
        positions[i] = modules[i].snapshotOdometryPosition(samplerRotScratch);
        states[i] = modules[i].snapshotOdometryState(samplerRotScratch);
        latencyScratch[i] = modules[i].getOdometryLatencySeconds();
      }
      Rotation2d yaw = pigeon.getLatencyCompensatedRotation2d();
      double gyroOmega = pigeon.getCachedAngularVelocityZRadiansPerSecond();
      double pitchDeg = pigeon.getCachedPitchDegrees();
      double rollDeg = pigeon.getCachedRollDegrees();
      double meanLatency = SampleTimeMath.averageLatencySeconds(latencyScratch);
      double ts = SampleTimeMath.latencyCompensatedTimestamp(Timer.getFPGATimestamp(), meanLatency);
      return new OdometrySample(
          ts, yaw, positions, Double.NaN, Double.NaN, pitchDeg, rollDeg, states, gyroOmega);
    }
  }

  @Override
  public int drainHighRateSamples(List<OdometrySample> out) {
    return odometryQueue.drainInto(out);
  }

  @Override
  public void readInputs(Inputs out) {
    out.odometrySamples.clear();
    odometryQueue.drainInto(out.odometrySamples);
    synchronized (signalLock) {
      for (BaseStatusSignal[] group : signalGroups) {
        BaseStatusSignal.refreshAll(group);
      }
      for (int i = 0; i < 4; i++) {
        modules[i].readInputs();
        modules[i].copyPositionInto(out.modulePositions[i]);
        modules[i].copyStateInto(out.moduleStates[i]);
        out.driveStatorCurrentsA[i] = modules[i].getDriveStatorCurrentAmps();
        out.driveSupplyCurrentsA[i] = modules[i].getDriveSupplyCurrentAmps();
        out.driveVoltagesV[i] = modules[i].getVoltageDrive();
        out.turnVoltagesV[i] = modules[i].getVoltageTurn();
        out.turnVelocitiesRadPerSec[i] = modules[i].getTurnVelocityRadPerSec();
        out.driveClosedLoopFeedForward[i] = modules[i].getClosedLoopFeedForward();
        out.usesTorqueCurrentControl[i] = modules[i].usesTorqueCurrentControl();
        out.driveTempsC[i] = modules[i].getDriveTempCelsius();
        out.turnTempsC[i] = modules[i].getTurnTempCelsius();
      }
      out.yaw = pigeon.getLatencyCompensatedRotation2d();
      out.gyroOmegaRadPerSec = pigeon.getCachedAngularVelocityZRadiansPerSecond();
      out.pitchDegrees = pigeon.getCachedPitchDegrees();
      out.rollDegrees = pigeon.getCachedRollDegrees();
      out.linearAccelRobot = pigeon.getCachedLinearAccelerationMetersPerSecondSquared();
    }
    out.batteryVoltageV = RobotController.getBatteryVoltage();
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    if (!asyncConfigExecutor.isShutdown()) {
      asyncConfigExecutor.execute(
          () -> {
            for (SwerveModule m : modules) {
              m.setNeutralCoast(coast);
            }
          });
    }
  }

  @Override
  public void setDriveSupplyCurrentLimit(double perMotorAmps) {
    if (!asyncConfigExecutor.isShutdown()) {
      asyncConfigExecutor.execute(
          () -> {
            for (SwerveModule m : modules) {
              m.setDriveSupplyCurrentLimit(perMotorAmps);
            }
          });
    }
  }

  @Override
  public void close() {
    odometrySampler.close();
    asyncConfigExecutor.shutdownNow();
  }

  @Override
  public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
    for (int i = 0; i < 4; i++) {
      modules[i].setCommand(commands[i], forceAngleAndBrake);
    }
  }

  @Override
  public void setVoltageDriveStraight(double volts) {
    for (SwerveModule m : modules) {
      m.setVoltageDriveStraight(volts);
    }
  }

  @Override
  public void setVoltageTurn(double volts) {
    for (SwerveModule m : modules) {
      m.setVoltageTurn(volts);
    }
  }

  @Override
  public void updateConnectionAlerts() {
    pigeon.updateConnectionAlert();
    for (SwerveModule m : modules) {
      m.updateConnectionAlerts();
    }
  }
}
