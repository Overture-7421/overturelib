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
import com.overture.lib.utils.PhoenixUtil;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDouble;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/**
 * Production Phoenix 6 adapter for {@link PigeonIO}, wrapping a CTRE {@link Pigeon2} and
 * subscribing its odometry (200 Hz) and motion (100 Hz) status signals.
 *
 * <p>Instantiated automatically by {@link OverPigeon#OverPigeon(int, CANBus)}; robot code should
 * interact with {@link OverPigeon} rather than this class directly.
 */
final class PhoenixPigeonIO implements PigeonIO {
  private static final double kDefaultMotionSignalHz = 100.0;
  private static final double kDefaultOdometrySignalHz = 250.0;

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

  private final SimDevice simAccelDevice;
  private final SimDouble simAccelX;
  private final SimDouble simAccelY;
  private final SimDouble simAccelZ;

  /**
   * Constructs a Phoenix 6 Pigeon 2 adapter on {@code canbus} and subscribes its odometry and
   * motion status signals.
   *
   * @param deviceId Pigeon 2 CAN ID
   * @param canbus CAN bus handle (defaults to RIO bus when null)
   */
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

    linearAccelSignals = buildLinearAccelSignals();
    odometrySignals = new BaseStatusSignal[] {yawSignal, angularVelocityZWorldSignal};
    simTiltSignals = new BaseStatusSignal[] {rollSignal, pitchSignal};

    simAccelDevice = createSimAccelDevice(deviceId);
    simAccelX = createSimAccelAxis(simAccelDevice, "accelX");
    simAccelY = createSimAccelAxis(simAccelDevice, "accelY");
    simAccelZ = createSimAccelAxis(simAccelDevice, "accelZ");
    chassisSignals = buildChassisSignals();
    configureSignalFrequencies();
  }

  /** Builds the 6-signal raw accelerometer plus gravity-vector refresh array. */
  private BaseStatusSignal[] buildLinearAccelSignals() {
    return new BaseStatusSignal[] {
      accelerationXSignal,
      accelerationYSignal,
      accelerationZSignal,
      gravityVectorXSignal,
      gravityVectorYSignal,
      gravityVectorZSignal
    };
  }

  /** Creates the simulator accelerometer {@link SimDevice} channel in desktop simulation only. */
  private static SimDevice createSimAccelDevice(int deviceId) {
    return RobotBase.isSimulation()
        ? SimDevice.create(OverPigeon.simAccelDeviceName(deviceId))
        : null;
  }

  /** Registers one double input axis on {@code simDevice}, or returns {@code null} on hardware. */
  private static SimDouble createSimAccelAxis(SimDevice simDevice, String name) {
    return simDevice != null ? simDevice.createDouble(name, SimDevice.Direction.INPUT, 0.0) : null;
  }

  /** Selects the batched chassis signal set appropriate for simulation vs real hardware. */
  private BaseStatusSignal[] buildChassisSignals() {
    if (simAccelDevice != null) {
      return new BaseStatusSignal[] {
        yawSignal, angularVelocityZWorldSignal, rollSignal, pitchSignal
      };
    }
    return new BaseStatusSignal[] {
      yawSignal,
      angularVelocityZWorldSignal,
      rollSignal,
      pitchSignal,
      accelerationXSignal,
      accelerationYSignal,
      accelerationZSignal,
      gravityVectorXSignal,
      gravityVectorYSignal,
      gravityVectorZSignal
    };
  }

  /**
   * Applies default 250 Hz odometry and 100 Hz motion/tilt update rates on the Pigeon 2 and
   * optimizes unused status signals to CTRE's 4 Hz logging floor.
   */
  private void configureSignalFrequencies() {
    BaseStatusSignal.setUpdateFrequencyForAll(
        kDefaultOdometrySignalHz, yawSignal, angularVelocityZWorldSignal);
    BaseStatusSignal.setUpdateFrequencyForAll(kDefaultMotionSignalHz, linearAccelSignals);
    BaseStatusSignal.setUpdateFrequencyForAll(kDefaultMotionSignalHz, simTiltSignals);
    PhoenixUtil.tryUntilOK(PhoenixUtil.kDefaultBootAttempts, device::optimizeBusUtilization);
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
  public double getCachedPitchDegrees() {
    return pitchSignal.getValueAsDouble();
  }

  @Override
  public double getCachedRollDegrees() {
    return rollSignal.getValueAsDouble();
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
    return PhoenixUtil.tryUntilOK(
            PhoenixUtil.kDefaultBootAttempts, () -> device.getConfigurator().apply(config))
        .isOK();
  }

  @Override
  public boolean readMountPose(MountPoseConfigs out) {
    return PhoenixUtil.tryUntilOK(
            PhoenixUtil.kDefaultBootAttempts, () -> device.getConfigurator().refresh(out))
        .isOK();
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
