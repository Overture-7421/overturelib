// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.utils.Logging;
import java.util.Arrays;
import java.util.stream.Stream;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.RobotController;

/**
 * Production Phoenix 6 adapter for {@link DrivetrainIO} (four {@link SwerveModule}s + Pigeon 2).
 */
final class PhoenixDrivetrainIO implements DrivetrainIO {
  private final SwerveModule[] modules;
  private final OverPigeon pigeon;
  private final BaseStatusSignal[][] signalGroups;
  private final SwerveModuleVelocity[] targetStates = new SwerveModuleVelocity[4];

  PhoenixDrivetrainIO(SwerveChassisConfig config) {
    CANBus bus = new CANBus(config.canBusName);
    this.pigeon = config.pigeon != null ? config.pigeon : new OverPigeon(config.pigeonId, bus);
    SwerveModuleConfig fl = withBus(config.frontLeft, bus);
    SwerveModuleConfig fr = withBus(config.frontRight, bus);
    SwerveModuleConfig bl = withBus(config.backLeft, bus);
    SwerveModuleConfig br = withBus(config.backRight, bus);
    this.modules =
        new SwerveModule[] {
          new SwerveModule(fl), new SwerveModule(fr), new SwerveModule(bl), new SwerveModule(br)
        };
    this.signalGroups = buildSignalGroups(this.modules, this.pigeon);
  }

  private static SwerveModuleConfig withBus(SwerveModuleConfig cfg, CANBus bus) {
    SwerveModuleConfig copy = new SwerveModuleConfig(cfg);
    if (copy.CanBus == null || copy.CanBus.getName().isEmpty()) {
      copy.CanBus = bus;
    }
    return copy;
  }

  private static BaseStatusSignal[][] buildSignalGroups(SwerveModule[] mods, OverPigeon pigeon) {
    boolean oneBus = true;
    for (int i = 1; i < mods.length; i++) {
      oneBus &= mods[i].getCanBus().equals(mods[0].getCanBus());
    }
    if (oneBus && pigeon.getCanBus().equals(mods[0].getCanBus())) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(mods).flatMap(m -> Arrays.stream(m.getInputSignals())),
                  Arrays.stream(pigeon.getOdometrySignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[mods.length + 1][];
    for (int i = 0; i < mods.length; i++) {
      groups[i] = mods[i].getInputSignals();
    }
    groups[mods.length] = pigeon.getOdometrySignals();
    return groups;
  }

  @Override
  public void readInputs(Inputs out) {
    for (BaseStatusSignal[] group : signalGroups) {
      BaseStatusSignal.refreshAll(group);
    }
    for (int i = 0; i < 4; i++) {
      modules[i].readInputs();
      out.modulePositions[i] = modules[i].getPosition();
      out.moduleStates[i] = modules[i].getState();
      out.driveStatorCurrentsA[i] = modules[i].getDriveStatorCurrentAmps();
      out.driveSupplyCurrentsA[i] = modules[i].getDriveSupplyCurrentAmps();
      out.driveVoltagesV[i] = modules[i].getVoltageDrive();
    }
    out.yaw = pigeon.getLatencyCompensatedRotation2d();
    out.gyroOmegaRadPerSec = pigeon.getCachedAngularVelocityZRadiansPerSecond();
    out.linearAccelRobot = pigeon.getLinearAccelerationMetersPerSecondSquared();
    out.batteryVoltageV = RobotController.getBatteryVoltage();
  }

  @Override
  public boolean isUsingTorqueCurrentControl() {
    return modules[0].isUsingTorqueCurrentControl();
  }

  @Override
  public SwerveModuleVelocity conditionTargetState(int index, SwerveModuleVelocity raw) {
    return modules[index].conditionTargetState(raw);
  }

  @Override
  public void setDirectTorqueCurrentState(
      int index,
      SwerveModuleVelocity conditioned,
      double azimuthVelocityRadPerSec,
      double torqueCurrentA,
      double maxAbsDutyCycle,
      boolean forceAngle) {
    modules[index].setDirectTorqueCurrentState(
        conditioned, azimuthVelocityRadPerSec, torqueCurrentA, maxAbsDutyCycle, forceAngle);
  }

  @Override
  public void setVelocityState(
      int index,
      SwerveModuleVelocity target,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double ffAmps,
      double ffVolts,
      boolean forceAngle) {
    modules[index].setState(
        target, azimuthVelocityRadPerSec, wheelAccelMps2, ffAmps, ffVolts, forceAngle);
  }

  @Override
  public void setVoltageDriveStraight(double volts) {
    for (SwerveModule m : modules) {
      m.setVoltageDriveStraight(volts);
    }
  }

  @Override
  public SwerveModuleVelocity getTargetState(int index) {
    return modules[index].getTargetState();
  }

  @Override
  public void publishTelemetry(
      Pose2d latestPose,
      ChassisVelocities desiredSpeeds,
      ChassisVelocities currentSpeeds,
      double estimatedMu,
      double estimatedBatteryROhm,
      double currentBudgetA,
      Translation2d activeCenterOfRotation,
      boolean slipping,
      double posStdDevM,
      double headingStdDevRad,
      SwerveModuleVelocity[] measuredStates,
      SwerveModulePosition[] measuredPositions) {
    Logging.logPose("/Swerve/Chassis/Pose", latestPose, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/DesiredSpeeds", desiredSpeeds, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/CurrentSpeeds", currentSpeeds, Logging.Destination.BOTH);

    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedMu", estimatedMu, "", Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedBatteryR",
        estimatedBatteryROhm,
        "ohm",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/CurrentBudgetA", currentBudgetA, "A", Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/CenterOfRotation/X",
        activeCenterOfRotation.getX(),
        "m",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/CenterOfRotation/Y",
        activeCenterOfRotation.getY(),
        "m",
        Logging.Destination.BOTH);

    Logging.logBoolean(
        "/Swerve/Chassis/PoseEstimator/Slipping", slipping, Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/PositionStdDev",
        posStdDevM,
        "m",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/HeadingStdDev",
        headingStdDevRad,
        "rad",
        Logging.Destination.LOG_ONLY);

    Logging.logModuleStates("/Swerve/Modules/States", measuredStates, Logging.Destination.BOTH);
    for (int i = 0; i < 4; i++) {
      targetStates[i] = modules[i].getTargetState();
      modules[i].logTelemetry();
    }
    Logging.logModuleStates("/Swerve/Modules/TargetStates", targetStates, Logging.Destination.BOTH);
    Logging.logModulePositions(
        "/Swerve/Modules/Positions", measuredPositions, Logging.Destination.LOG_ONLY);
  }

  @Override
  public void updateConnectionAlerts() {
    pigeon.updateConnectionAlert();
    for (SwerveModule m : modules) {
      m.updateConnectionAlerts();
    }
  }
}
