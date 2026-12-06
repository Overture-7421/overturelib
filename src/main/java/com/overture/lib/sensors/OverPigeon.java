// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.util.Objects;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDouble;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.util.Alert;

/**
 * A Pigeon 2 that raises a driver station alert when it stops responding and provides
 * gravity-compensated, mount-pose-rotated robot-frame linear acceleration.
 *
 * <p>Phoenix 6 applies {@link MountPoseConfigs} to {@code Yaw/Pitch/Roll} and {@code
 * AngularVelocity*World}, but reports {@code AccelerationX/Y/Z} and {@code GravityVectorX/Y/Z} in
 * the Pigeon's own case axes with gravity included. {@link OverPigeon} reads {@link
 * MountPoseConfigs} from the device on construction, subtracts the 3D gravity vector, and rotates
 * the resulting linear acceleration into the robot's coordinate frame (+X forward, +Y left, +Z up).
 */
public class OverPigeon extends Pigeon2 {
  /** Standard gravity in meters per second squared, used to convert Pigeon {@code g} signals. */
  public static final double kStandardGravityMetersPerSecondSquared = 9.80665;

  private static final double kDefaultMotionSignalHz = 100.0;
  private static final double kDefaultOdometrySignalHz = 200.0;

  private final CANBus canBus;
  private final Alert isConnectedAlert;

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

  // Precomputed 3x3 mount-pose rotation transform shared with PigeonMath and in-process tests.
  private volatile PigeonMath.MountPoseTransform mountPoseTransform =
      PigeonMath.MountPoseTransform.IDENTITY;

  /**
   * Constructs an OverPigeon on the default CAN bus and reads its stored {@link MountPoseConfigs}.
   *
   * @param deviceId the CAN id of the Pigeon
   */
  public OverPigeon(int deviceId) {
    this(deviceId, new CANBus(""));
  }

  /**
   * Constructs an OverPigeon and reads its stored {@link MountPoseConfigs} from the device.
   *
   * @param deviceId the CAN id of the Pigeon
   * @param canbus the CAN bus the Pigeon lives on
   */
  public OverPigeon(int deviceId, CANBus canbus) {
    super(deviceId, canbus);
    this.canBus = canbus != null ? canbus : new CANBus("");

    String busLabel =
        (canbus != null && !canbus.getName().isEmpty()) ? ("@" + canbus.getName()) : "";
    isConnectedAlert =
        new Alert(
            "Devices",
            "Pigeon-" + deviceId + busLabel,
            "Pigeon " + deviceId + busLabel + " is not connected",
            Alert.Level.MEDIUM);

    yawSignal = getYaw(false);
    pitchSignal = getPitch(false);
    rollSignal = getRoll(false);
    accelerationXSignal = getAccelerationX(false);
    accelerationYSignal = getAccelerationY(false);
    accelerationZSignal = getAccelerationZ(false);
    gravityVectorXSignal = getGravityVectorX(false);
    gravityVectorYSignal = getGravityVectorY(false);
    gravityVectorZSignal = getGravityVectorZ(false);
    angularVelocityZWorldSignal = getAngularVelocityZWorld(false);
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
      SimDevice dev = SimDevice.create(simAccelDeviceName(deviceId));
      simAccelDevice = dev;
      if (dev != null) {
        simAccelX = dev.createDouble("accelX", SimDevice.Direction.INPUT, 0.0);
        simAccelY = dev.createDouble("accelY", SimDevice.Direction.INPUT, 0.0);
        simAccelZ = dev.createDouble("accelZ", SimDevice.Direction.INPUT, 0.0);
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

    refreshMountPose();
  }

  /**
   * Constructs an OverPigeon, applies the given {@link Pigeon2Configuration}, and caches its {@link
   * MountPoseConfigs} for robot-frame acceleration rotation.
   *
   * @param deviceId the CAN id of the Pigeon
   * @param canbus the CAN bus the Pigeon lives on
   * @param config configuration to apply to the Pigeon
   */
  public OverPigeon(int deviceId, CANBus canbus, Pigeon2Configuration config) {
    this(deviceId, canbus);
    Objects.requireNonNull(config, "config");
    getConfigurator().apply(config);
    setCachedMountPose(config.MountPose);
  }

  /** Raises the disconnection alert when the device stops responding. */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }

  /**
   * Reads {@link MountPoseConfigs} from the Pigeon 2 over CAN and updates the cached
   * Pigeon-to-robot rotation matrix.
   *
   * <p>Called automatically during construction. Call again at initialization only if robot code
   * writes a new {@link MountPoseConfigs} directly through {@code getConfigurator().apply(...)}
   * after constructing this {@link OverPigeon}; do not call from a periodic loop.
   *
   * @return {@code true} if the config read succeeded; {@code false} if the device did not respond
   */
  public final boolean refreshMountPose() {
    MountPoseConfigs mountPose = new MountPoseConfigs();
    StatusCode status = getConfigurator().refresh(mountPose);
    if (status.isOK()) {
      setCachedMountPose(mountPose);
      return true;
    }
    return false;
  }

  /**
   * Updates the cached Pigeon-to-robot rotation matrix from the given {@link MountPoseConfigs}
   * without performing a CAN read.
   *
   * @param mountPose mount pose configuration
   */
  public final void setCachedMountPose(MountPoseConfigs mountPose) {
    mountPoseTransform = PigeonMath.MountPoseTransform.fromMountPose(mountPose);
  }

  public static Rotation3d mountPoseToRobotRotation(MountPoseConfigs mountPose) {
    return PigeonMath.mountPoseToRobotRotation(mountPose);
  }

  public static double subtractGravityMetersPerSecondSquared(
      double accelerationGs, double gravityVectorGs) {
    return PigeonMath.subtractGravityMetersPerSecondSquared(accelerationGs, gravityVectorGs);
  }

  public static Translation3d toRobotLinearAccelerationMetersPerSecondSquared(
      double accelXGs,
      double accelYGs,
      double accelZGs,
      double gravityXGs,
      double gravityYGs,
      double gravityZGs,
      MountPoseConfigs mountPose) {
    return PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
        accelXGs, accelYGs, accelZGs, gravityXGs, gravityYGs, gravityZGs, mountPose);
  }

  public static String simAccelDeviceName(int deviceId) {
    return PigeonMath.simAccelDeviceName(deviceId);
  }

  public static Translation3d subtractChassisGravity(
      double axMps2, double ayMps2, double azMps2, double rollRad, double pitchRad) {
    return PigeonMath.subtractChassisGravity(axMps2, ayMps2, azMps2, rollRad, pitchRad);
  }

  private Translation3d readCachedSimulatedLinearAcceleration3d() {
    double rollRad = Units.degreesToRadians(rollSignal.getValueAsDouble());
    double pitchRad = Units.degreesToRadians(pitchSignal.getValueAsDouble());
    return subtractChassisGravity(
        simAccelX.get(), simAccelY.get(), simAccelZ.get(), rollRad, pitchRad);
  }

  private void refreshLinearAccelSourceSignals() {
    if (simAccelDevice != null) {
      BaseStatusSignal.refreshAll(simTiltSignals);
    } else {
      BaseStatusSignal.refreshAll(linearAccelSignals);
    }
  }

  public double getLinearAccelerationXMetersPerSecondSquared() {
    refreshLinearAccelSourceSignals();
    if (simAccelDevice != null) {
      return readCachedSimulatedLinearAcceleration3d().getX();
    }
    return mountPoseTransform.toRobotX(
        accelerationXSignal.getValueAsDouble(),
        accelerationYSignal.getValueAsDouble(),
        accelerationZSignal.getValueAsDouble(),
        gravityVectorXSignal.getValueAsDouble(),
        gravityVectorYSignal.getValueAsDouble(),
        gravityVectorZSignal.getValueAsDouble());
  }

  public double getLinearAccelerationYMetersPerSecondSquared() {
    refreshLinearAccelSourceSignals();
    if (simAccelDevice != null) {
      return readCachedSimulatedLinearAcceleration3d().getY();
    }
    return mountPoseTransform.toRobotY(
        accelerationXSignal.getValueAsDouble(),
        accelerationYSignal.getValueAsDouble(),
        accelerationZSignal.getValueAsDouble(),
        gravityVectorXSignal.getValueAsDouble(),
        gravityVectorYSignal.getValueAsDouble(),
        gravityVectorZSignal.getValueAsDouble());
  }

  public Translation2d getLinearAccelerationMetersPerSecondSquared() {
    refreshLinearAccelSourceSignals();
    return getCachedLinearAccelerationMetersPerSecondSquared();
  }

  public Translation2d getCachedLinearAccelerationMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      Translation3d lin = readCachedSimulatedLinearAcceleration3d();
      return new Translation2d(lin.getX(), lin.getY());
    }
    return mountPoseTransform.toRobot2d(
        accelerationXSignal.getValueAsDouble(),
        accelerationYSignal.getValueAsDouble(),
        accelerationZSignal.getValueAsDouble(),
        gravityVectorXSignal.getValueAsDouble(),
        gravityVectorYSignal.getValueAsDouble(),
        gravityVectorZSignal.getValueAsDouble());
  }

  public Translation3d getLinearAcceleration3dMetersPerSecondSquared() {
    refreshLinearAccelSourceSignals();
    return getCachedLinearAcceleration3dMetersPerSecondSquared();
  }

  public Translation3d getCachedLinearAcceleration3dMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      return readCachedSimulatedLinearAcceleration3d();
    }
    return mountPoseTransform.toRobot3d(
        accelerationXSignal.getValueAsDouble(),
        accelerationYSignal.getValueAsDouble(),
        accelerationZSignal.getValueAsDouble(),
        gravityVectorXSignal.getValueAsDouble(),
        gravityVectorYSignal.getValueAsDouble(),
        gravityVectorZSignal.getValueAsDouble());
  }

  /**
   * Refreshes and returns the mount-calibrated yaw angular velocity about the world Z axis, in
   * radians per second.
   *
   * @return yaw angular velocity, in radians per second
   */
  public double getAngularVelocityZRadiansPerSecond() {
    return Units.degreesToRadians(angularVelocityZWorldSignal.refresh().getValueAsDouble());
  }

  /** Returns the CAN bus this Pigeon lives on. */
  public CANBus getCanBus() {
    return canBus;
  }

  /** Returns the 200 Hz yaw and world-Z angular velocity signals for batched refresh. */
  public BaseStatusSignal[] getOdometrySignals() {
    return odometrySignals;
  }

  /**
   * Returns all chassis-relevant signals (yaw, yaw-rate, and linear acceleration / tilt sources)
   * for a single batched {@link BaseStatusSignal#refreshAll(BaseStatusSignal...)} pass.
   */
  public BaseStatusSignal[] getChassisSignals() {
    return chassisSignals;
  }

  /**
   * Returns the latency-compensated heading from the most recently refreshed yaw and yaw-rate
   * signals.
   */
  public Rotation2d getLatencyCompensatedRotation2d() {
    double yawDeg =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(yawSignal, angularVelocityZWorldSignal);
    return Rotation2d.fromDegrees(yawDeg);
  }

  /** Returns the cached world-Z angular velocity in rad/s from the most recent batched refresh. */
  public double getCachedAngularVelocityZRadiansPerSecond() {
    return Units.degreesToRadians(angularVelocityZWorldSignal.getValueAsDouble());
  }
}
