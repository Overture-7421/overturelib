// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.hal.SimDevice;
import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Production Phoenix 6 adapter for {@link PigeonIO}, wrapping a CTRE {@link Pigeon2} and
 * subscribing its odometry (200 Hz) and motion (100 Hz) status signals.
 *
 * <p>Instantiated automatically by {@link OverPigeon#OverPigeon(int, CANBus)}; robot code should
 * interact with {@link OverPigeon} rather than this class directly.
 */
final class PhoenixPigeonIO implements PigeonIO {
  private static final double kDefaultMotionSignalHz = 100.0;
  private static final double kDefaultOdometrySignalHz = 200.0;

  private final Pigeon2 device;
  private final CANBus canBus;

  private final StatusSignal<Angle> yawSignal;
  private final StatusSignal<Angle> pitchSignal;
  private final StatusSignal<Angle> rollSignal;
  private final StatusSignal<LinearAcceleration> accelerationXSignal;
  private final StatusSignal<LinearAcceleration> accelerationYSignal;
  private final StatusSignal<LinearAcceleration> accelerationZSignal;
  private final StatusSignal<Double> gravityVectorXSignal;
  private final StatusSignal<Double> gravityVectorYSignal;
  private final StatusSignal<Double> gravityVectorZSignal;
  private final StatusSignal<AngularVelocity> angularVelocityZWorldSignal;
  private final BaseStatusSignal[] linearAccelSignals;
  private final BaseStatusSignal[] odometrySignals;
  private final BaseStatusSignal[] chassisSignals;
  private final BaseStatusSignal[] simTiltSignals;

  // Companion HAL SimDevice ("CANGyro:Pigeon 2 (v6)[<id>]/Accel") created only in simulation so
  // simulators such as wpi-emulator can feed chassis-frame proper acceleration directly into the
  // mapped Pigeon 2 device even though CTRE's Pigeon2SimState exposes no accelerometer inputs.
  private final SimDevice simAccelDevice;
  private final SimDouble simAccelX;
  private final SimDouble simAccelY;
  private final SimDouble simAccelZ;

  PhoenixPigeonIO(int deviceId, CANBus canbus) {
    this.canBus = canbus != null ? canbus : new CANBus("");
    this.device = new Pigeon2(deviceId, this.canBus);

    yawSignal = device.getYaw(false);
    pitchSignal = device.getPitch(false);
    rollSignal = device.getRoll(false);
    accelerationXSignal = device.getAccelerationX(false);
    accelerationYSignal = device.getAccelerationY(false);
    accelerationZSignal = device.getAccelerationZ(false);
    gravityVectorXSignal = device.getGravityVectorX(false);
    gravityVectorYSignal = device.getGravityVectorY(false);
    gravityVectorZSignal = device.getGravityVectorZ(false);
    angularVelocityZWorldSignal = device.getAngularVelocityZWorld(false);
    linearAccelSignals =
        new BaseStatusSignal[] {
          accelerationXSignal,
          accelerationYSignal,
          accelerationZSignal,
          gravityVectorXSignal,
          gravityVectorYSignal,
          gravityVectorZSignal
        };
    odometrySignals = new BaseStatusSignal[] {yawSignal, angularVelocityZWorldSignal};
    simTiltSignals = new BaseStatusSignal[] {rollSignal, pitchSignal};

    if (RobotBase.isSimulation()) {
      SimDevice dev = SimDevice.create(OverPigeon.simAccelDeviceName(deviceId));
      simAccelDevice = dev;
      if (dev != null) {
        simAccelX = dev.createDouble("accelX", SimDevice.Direction.kInput, 0.0);
        simAccelY = dev.createDouble("accelY", SimDevice.Direction.kInput, 0.0);
        simAccelZ = dev.createDouble("accelZ", SimDevice.Direction.kInput, 0.0);
      } else {
        simAccelX = null;
        simAccelY = null;
        simAccelZ = null;
      }
    } else {
      simAccelDevice = null;
      simAccelX = null;
      simAccelY = null;
      simAccelZ = null;
    }

    chassisSignals =
        simAccelDevice != null
            ? new BaseStatusSignal[] {
              yawSignal, angularVelocityZWorldSignal, rollSignal, pitchSignal
            }
            : new BaseStatusSignal[] {
              yawSignal,
              angularVelocityZWorldSignal,
              accelerationXSignal,
              accelerationYSignal,
              accelerationZSignal,
              gravityVectorXSignal,
              gravityVectorYSignal,
              gravityVectorZSignal
            };

    // High-rate yaw and yaw-rate for zero-lag odometry and heading latency compensation.
    BaseStatusSignal.setUpdateFrequencyForAll(
        kDefaultOdometrySignalHz, yawSignal, angularVelocityZWorldSignal);

    // On CAN 2.0 these default to 10 Hz, which is too slow to catch wheel slip or collisions.
    BaseStatusSignal.setUpdateFrequencyForAll(
        kDefaultMotionSignalHz,
        accelerationXSignal,
        accelerationYSignal,
        accelerationZSignal,
        gravityVectorXSignal,
        gravityVectorYSignal,
        gravityVectorZSignal);
  }

  @Override
  public boolean hasSimAccelChannel() {
    return simAccelDevice != null;
  }

  @Override
  public void refreshLinearAccelSignals() {
    if (simAccelDevice != null) {
      BaseStatusSignal.refreshAll(simTiltSignals);
    } else {
      BaseStatusSignal.refreshAll(linearAccelSignals);
    }
  }

  @Override
  public void readCachedSimAccel(SimAccelSample out) {
    out.rollDeg = rollSignal.getValueAsDouble();
    out.pitchDeg = pitchSignal.getValueAsDouble();
    out.properAccelXMps2 = simAccelX.get();
    out.properAccelYMps2 = simAccelY.get();
    out.properAccelZMps2 = simAccelZ.get();
  }

  @Override
  public void readCachedLinearAccelSignals(AccelSample out) {
    out.accelXGs = accelerationXSignal.getValueAsDouble();
    out.accelYGs = accelerationYSignal.getValueAsDouble();
    out.accelZGs = accelerationZSignal.getValueAsDouble();
    out.gravityXGs = gravityVectorXSignal.getValueAsDouble();
    out.gravityYGs = gravityVectorYSignal.getValueAsDouble();
    out.gravityZGs = gravityVectorZSignal.getValueAsDouble();
  }

  @Override
  public double getLatencyCompensatedYawDegrees() {
    return BaseStatusSignal.getLatencyCompensatedValueAsDouble(
        yawSignal, angularVelocityZWorldSignal);
  }

  @Override
  public double getCachedAngularVelocityZDegreesPerSecond() {
    return angularVelocityZWorldSignal.getValueAsDouble();
  }

  @Override
  public double refreshAngularVelocityZDegreesPerSecond() {
    return angularVelocityZWorldSignal.refresh().getValueAsDouble();
  }

  @Override
  public double getYawDegrees() {
    return yawSignal.refresh().getValueAsDouble();
  }

  @Override
  public double getPitchDegrees() {
    return pitchSignal.refresh().getValueAsDouble();
  }

  @Override
  public double getRollDegrees() {
    return rollSignal.refresh().getValueAsDouble();
  }

  @Override
  public void setYawDegrees(double yawDegrees) {
    device.setYaw(yawDegrees);
  }

  @Override
  public boolean isConnected() {
    return device.isConnected();
  }

  @Override
  public boolean applyConfig(Pigeon2Configuration config) {
    return device.getConfigurator().apply(config).isOK();
  }

  @Override
  public boolean readMountPose(MountPoseConfigs out) {
    return device.getConfigurator().refresh(out).isOK();
  }

  @Override
  public BaseStatusSignal[] getOdometrySignals() {
    return odometrySignals;
  }

  @Override
  public BaseStatusSignal[] getChassisSignals() {
    return chassisSignals;
  }

  @Override
  public CANBus getCanBus() {
    return canBus;
  }
}
