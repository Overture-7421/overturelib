// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.utils.HardwareConfigQueue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;

/**
 * Production Phoenix 6 adapter for {@link DrivetrainIO} (four {@link PhoenixSwerveModuleIO}
 * corners, Pigeon 2, and a 250 Hz {@link OdometrySampler}).
 */
final class PhoenixDrivetrainIO implements DrivetrainIO {
  private static final double kWaitTimeoutSeconds = 2.0 / OdometrySampler.kDefaultRateHz;

  private final PhoenixSwerveModuleIO[] moduleIOs;
  private final OverPigeon pigeon;
  private final BaseStatusSignal[][] signalGroups;
  private final BaseStatusSignal[][] odometryGroups;
  private final OdometryQueue odometryQueue = new OdometryQueue();
  private final OdometrySampler odometrySampler;
  private final Object signalLock = new Object();
  private final double[] latencyScratch = new double[4];

  /** Constructs hardware swerve corners, Pigeon 2, signal groups, and starts high-rate sampling. */
  PhoenixDrivetrainIO(SwerveChassisConfig config) {
    this.pigeon =
        config.pigeon != null ? config.pigeon : new OverPigeon(config.pigeonId, config.canBus);
    ResolvedModuleConfig[] resolved = config.modules();
    this.moduleIOs = new PhoenixSwerveModuleIO[4];
    for (int i = 0; i < 4; i++) {
      this.moduleIOs[i] =
          new PhoenixSwerveModuleIO(
              resolved[i],
              config.phoenixCustomizers,
              config.profile.driveMotor(),
              config.profile.turnMotor());
    }
    boolean singleBus = sharesSingleCanBus(resolved, this.pigeon);
    boolean canFd = singleBus && config.canBus.isNetworkFD();
    double samplerHz = (canFd && RobotBase.isReal()) ? OdometrySampler.kDefaultRateHz : 200.0;
    this.signalGroups = buildSignalGroups(this.moduleIOs, this.pigeon, singleBus);
    this.odometryGroups = buildOdometryGroups(this.moduleIOs, this.pigeon, singleBus);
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
  private static boolean sharesSingleCanBus(ResolvedModuleConfig[] mods, OverPigeon pigeon) {
    for (int i = 1; i < mods.length; i++) {
      if (!mods[i].canBus().equals(mods[0].canBus())) {
        return false;
      }
    }
    return pigeon.getCanBus().equals(mods[0].canBus());
  }

  /** Groups all control/telemetry signals into one array when devices share one CAN bus. */
  private static BaseStatusSignal[][] buildSignalGroups(
      PhoenixSwerveModuleIO[] ios, OverPigeon pigeon, boolean oneBus) {
    if (oneBus) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(ios).flatMap(m -> Arrays.stream(m.getInputSignals())),
                  Arrays.stream(pigeon.getChassisSignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[ios.length + 1][];
    for (int i = 0; i < ios.length; i++) {
      groups[i] = ios[i].getInputSignals();
    }
    groups[ios.length] = pigeon.getChassisSignals();
    return groups;
  }

  /**
   * Groups high-rate odometry signals (4 modules + Pigeon yaw/omega) for {@link OdometrySampler}.
   */
  private static BaseStatusSignal[][] buildOdometryGroups(
      PhoenixSwerveModuleIO[] ios, OverPigeon pigeon, boolean oneBus) {
    if (oneBus) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(ios).flatMap(m -> Arrays.stream(m.getOdometrySignals())),
                  Arrays.stream(pigeon.getOdometrySignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[ios.length + 1][];
    for (int i = 0; i < ios.length; i++) {
      groups[i] = ios[i].getOdometrySignals();
    }
    groups[ios.length] = pigeon.getOdometrySignals();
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
      double[] turnVelocitiesRps = new double[4];
      for (int i = 0; i < 4; i++) {
        moduleIOs[i].readOdometryInto(positions, states, turnVelocitiesRps, i);
        latencyScratch[i] = moduleIOs[i].getOdometryLatencySeconds();
      }
      Rotation2d yaw = pigeon.getLatencyCompensatedRotation2d();
      double gyroOmega = pigeon.getCachedAngularVelocityZRadiansPerSecond();
      double pitchDeg = pigeon.getCachedPitchDegrees();
      double rollDeg = pigeon.getCachedRollDegrees();
      double meanLatency = SampleTimeMath.averageLatencySeconds(latencyScratch);
      double ts = SampleTimeMath.latencyCompensatedTimestamp(Timer.getTimestamp(), meanLatency);
      return new OdometrySample(
          ts,
          yaw,
          positions,
          Double.NaN,
          Double.NaN,
          pitchDeg,
          rollDeg,
          states,
          gyroOmega,
          turnVelocitiesRps);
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
        moduleIOs[i].readInputsInto(out, i);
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
  public void applyOutput(DrivetrainCommand command) {
    ModuleActuatorCommand[] targets = command.modules();
    for (int i = 0; i < 4; i++) {
      moduleIOs[i].applyCommand(targets[i]);
    }
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    HardwareConfigQueue.enqueueNeutralMode(
        coast,
        () -> {
          for (PhoenixSwerveModuleIO m : moduleIOs) {
            if (!coast
                && RobotBase.isSimulation()
                && !edu.wpi.first.wpilibj.RobotState.isEnabled()) {
              return;
            }
            m.setNeutralCoast(coast);
          }
        });
  }

  @Override
  public void setDriveSupplyCurrentLimit(double perMotorAmps) {
    HardwareConfigQueue.enqueueWhenSimEnabled(
        () -> {
          for (PhoenixSwerveModuleIO m : moduleIOs) {
            if (RobotBase.isSimulation() && !edu.wpi.first.wpilibj.RobotState.isEnabled()) {
              return;
            }
            m.setDriveSupplyCurrentLimit(perMotorAmps);
          }
        });
  }

  @Override
  public void close() {
    odometrySampler.close();
  }

  @Override
  public void updateConnectionAlerts() {
    pigeon.updateConnectionAlert();
    for (PhoenixSwerveModuleIO m : moduleIOs) {
      m.updateConnectionAlerts();
    }
  }
}
