// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import java.util.Arrays;
import java.util.stream.Stream;
import org.wpilib.system.RobotController;

/**
 * Production Phoenix 6 adapter for {@link DrivetrainIO} (four {@link SwerveModule}s + Pigeon 2).
 */
final class PhoenixDrivetrainIO implements DrivetrainIO {
  private final SwerveModule[] modules;
  private final OverPigeon pigeon;
  private final BaseStatusSignal[][] signalGroups;

  /** Constructs hardware swerve modules, Pigeon 2, and batched CAN signal refresh groups. */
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
    this.signalGroups = buildSignalGroups(this.modules, this.pigeon);
  }

  /** Groups signals into one batched refresh array when all devices share a single CAN bus. */
  private static BaseStatusSignal[][] buildSignalGroups(SwerveModule[] mods, OverPigeon pigeon) {
    boolean oneBus = true;
    for (int i = 1; i < mods.length; i++) {
      oneBus &= mods[i].getCanBus().equals(mods[0].getCanBus());
    }
    if (oneBus && pigeon.getCanBus().equals(mods[0].getCanBus())) {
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

  @Override
  public void readInputs(Inputs out) {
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
      out.driveClosedLoopFeedForward[i] = modules[i].getClosedLoopFeedForward();
      out.usesTorqueCurrentControl[i] = modules[i].usesTorqueCurrentControl();
      out.driveTempsC[i] = modules[i].getDriveTempCelsius();
      out.turnTempsC[i] = modules[i].getTurnTempCelsius();
    }
    out.yaw = pigeon.getLatencyCompensatedRotation2d();
    out.gyroOmegaRadPerSec = pigeon.getCachedAngularVelocityZRadiansPerSecond();
    out.linearAccelRobot = pigeon.getCachedLinearAccelerationMetersPerSecondSquared();
    out.batteryVoltageV = RobotController.getBatteryVoltage();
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
  public void updateConnectionAlerts() {
    pigeon.updateConnectionAlert();
    for (SwerveModule m : modules) {
      m.updateConnectionAlerts();
    }
  }
}
