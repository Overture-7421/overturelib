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
  private final BaseStatusSignal[] simTiltSignals;

  // Companion HAL SimDevice ("CANGyro:Pigeon 2 (v6)[<id>]/Accel") created only in simulation so
  // simulators such as wpi-emulator can feed chassis-frame proper acceleration directly into the
  // mapped Pigeon 2 device even though CTRE's Pigeon2SimState exposes no accelerometer inputs.
  private final SimDevice simAccelDevice;
  private final SimDouble simAccelX;
  private final SimDouble simAccelY;
  private final SimDouble simAccelZ;

  // Cached 3x3 rotation matrix mapping Pigeon-frame vectors into robot-frame (+X fwd, +Y left, +Z
  // up) vectors. Defaults to identity (flat mount, arrow forward).
  private double r00 = 1.0;
  private double r01 = 0.0;
  private double r02 = 0.0;
  private double r10 = 0.0;
  private double r11 = 1.0;
  private double r12 = 0.0;
  private double r20 = 0.0;
  private double r21 = 0.0;
  private double r22 = 1.0;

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
    Rotation3d rot = mountPoseToRobotRotation(Objects.requireNonNull(mountPose, "mountPose"));
    Translation3d ex = new Translation3d(1.0, 0.0, 0.0).rotateBy(rot);
    Translation3d ey = new Translation3d(0.0, 1.0, 0.0).rotateBy(rot);
    Translation3d ez = new Translation3d(0.0, 0.0, 1.0).rotateBy(rot);
    r00 = ex.getX();
    r10 = ex.getY();
    r20 = ex.getZ();
    r01 = ey.getX();
    r11 = ey.getY();
    r21 = ey.getZ();
    r02 = ez.getX();
    r12 = ez.getY();
    r22 = ez.getZ();
  }

  /**
   * Builds the {@link Rotation3d} that rotates a vector measured in the Pigeon 2's case axes into
   * the robot's coordinate frame (+X forward, +Y left, +Z up) for a given {@link MountPoseConfigs}.
   *
   * <p>Matches Phoenix Tuner X's Mount Calibration conventions ({@code MountPoseYaw}: 0 = arrow
   * forward, -90 = arrow left, +90 = arrow right; {@code MountPosePitch}: +90 = X-up; {@code
   * MountPoseRoll}: 180 = upside-down).
   *
   * @param mountPose Pigeon 2 mount pose configuration
   * @return rotation mapping Pigeon-frame vectors to robot-frame vectors
   */
  public static Rotation3d mountPoseToRobotRotation(MountPoseConfigs mountPose) {
    Objects.requireNonNull(mountPose, "mountPose");
    return new Rotation3d(
        Units.degreesToRadians(mountPose.MountPoseRoll),
        Units.degreesToRadians(-mountPose.MountPosePitch),
        Units.degreesToRadians(-mountPose.MountPoseYaw));
  }

  /**
   * Converts a raw Pigeon acceleration reading and matching gravity-vector component (both in
   * {@code g}) into gravity-compensated linear acceleration in meters per second squared.
   *
   * @param accelerationGs raw Pigeon acceleration component, in {@code g}
   * @param gravityVectorGs Pigeon gravity-vector component along the same axis, in {@code g}
   * @return gravity-compensated linear acceleration, in meters per second squared
   */
  public static double subtractGravityMetersPerSecondSquared(
      double accelerationGs, double gravityVectorGs) {
    return (accelerationGs - gravityVectorGs) * kStandardGravityMetersPerSecondSquared;
  }

  /**
   * Subtracts the 3D gravity vector from raw Pigeon acceleration (all in {@code g}) and rotates the
   * resulting linear acceleration from Pigeon case axes into the robot coordinate frame (+X
   * forward, +Y left, +Z up), in meters per second squared.
   *
   * @param accelXGs raw Pigeon X acceleration, in {@code g}
   * @param accelYGs raw Pigeon Y acceleration, in {@code g}
   * @param accelZGs raw Pigeon Z acceleration, in {@code g}
   * @param gravityXGs Pigeon X gravity-vector component, in {@code g}
   * @param gravityYGs Pigeon Y gravity-vector component, in {@code g}
   * @param gravityZGs Pigeon Z gravity-vector component, in {@code g}
   * @param mountPose Pigeon mount pose configuration
   * @return gravity-compensated robot-frame linear acceleration, in {@code m/s^2}
   */
  public static Translation3d toRobotLinearAccelerationMetersPerSecondSquared(
      double accelXGs,
      double accelYGs,
      double accelZGs,
      double gravityXGs,
      double gravityYGs,
      double gravityZGs,
      MountPoseConfigs mountPose) {
    Translation3d pigeonLinear =
        new Translation3d(
            subtractGravityMetersPerSecondSquared(accelXGs, gravityXGs),
            subtractGravityMetersPerSecondSquared(accelYGs, gravityYGs),
            subtractGravityMetersPerSecondSquared(accelZGs, gravityZGs));
    return pigeonLinear.rotateBy(mountPoseToRobotRotation(mountPose));
  }

  /**
   * Returns the HAL {@link SimDevice} name used in simulation to receive chassis-frame proper
   * acceleration ({@code accelX}, {@code accelY}, {@code accelZ} in {@code m/s^2}) on the same
   * mapped {@code phoenix6/pigeon2} device.
   */
  public static String simAccelDeviceName(int deviceId) {
    return "CANGyro:Pigeon 2 (v6)[" + deviceId + "]/Accel";
  }

  /**
   * Subtracts 3D gravity from chassis-frame proper acceleration (in {@code m/s^2}) using robot roll
   * and pitch (in radians). Returns {@code (NaN, NaN, NaN)} if the proper-acceleration magnitude is
   * below {@code 1 m/s^2} (indicating an unpopulated simulator channel).
   */
  public static Translation3d subtractChassisGravity(
      double axMps2, double ayMps2, double azMps2, double rollRad, double pitchRad) {
    double normSq = axMps2 * axMps2 + ayMps2 * ayMps2 + azMps2 * azMps2;
    if (!Double.isFinite(normSq) || normSq < 1.0) {
      return new Translation3d(Double.NaN, Double.NaN, Double.NaN);
    }
    double g = kStandardGravityMetersPerSecondSquared;
    double gx = -g * Math.sin(pitchRad);
    double gy = g * Math.cos(pitchRad) * Math.sin(rollRad);
    double gz = g * Math.cos(pitchRad) * Math.cos(rollRad);
    return new Translation3d(axMps2 - gx, ayMps2 - gy, azMps2 - gz);
  }

  private Translation3d readSimulatedLinearAcceleration3d() {
    BaseStatusSignal.refreshAll(simTiltSignals);
    double rollRad = Units.degreesToRadians(rollSignal.getValueAsDouble());
    double pitchRad = Units.degreesToRadians(pitchSignal.getValueAsDouble());
    return subtractChassisGravity(
        simAccelX.get(), simAccelY.get(), simAccelZ.get(), rollRad, pitchRad);
  }

  /**
   * Refreshes the Pigeon accelerometer/gravity signals and returns the gravity-compensated,
   * mount-pose-rotated forward (+X) linear acceleration in the robot frame, in meters per second
   * squared.
   *
   * @return forward linear acceleration, in meters per second squared
   */
  public double getLinearAccelerationXMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      return readSimulatedLinearAcceleration3d().getX();
    }
    BaseStatusSignal.refreshAll(linearAccelSignals);
    double lx =
        subtractGravityMetersPerSecondSquared(
            accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble());
    double ly =
        subtractGravityMetersPerSecondSquared(
            accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble());
    double lz =
        subtractGravityMetersPerSecondSquared(
            accelerationZSignal.getValueAsDouble(), gravityVectorZSignal.getValueAsDouble());
    return r00 * lx + r01 * ly + r02 * lz;
  }

  /**
   * Refreshes the Pigeon accelerometer/gravity signals and returns the gravity-compensated,
   * mount-pose-rotated leftward (+Y) linear acceleration in the robot frame, in meters per second
   * squared.
   *
   * @return leftward linear acceleration, in meters per second squared
   */
  public double getLinearAccelerationYMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      return readSimulatedLinearAcceleration3d().getY();
    }
    BaseStatusSignal.refreshAll(linearAccelSignals);
    double lx =
        subtractGravityMetersPerSecondSquared(
            accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble());
    double ly =
        subtractGravityMetersPerSecondSquared(
            accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble());
    double lz =
        subtractGravityMetersPerSecondSquared(
            accelerationZSignal.getValueAsDouble(), gravityVectorZSignal.getValueAsDouble());
    return r10 * lx + r11 * ly + r12 * lz;
  }

  /**
   * Refreshes all six accelerometer/gravity signals in one batch and returns the
   * gravity-compensated, mount-pose-rotated planar linear acceleration in the robot frame, in
   * meters per second squared.
   *
   * @return robot-frame linear acceleration {@code (ax, ay)}, in meters per second squared
   */
  public Translation2d getLinearAccelerationMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      Translation3d lin = readSimulatedLinearAcceleration3d();
      return new Translation2d(lin.getX(), lin.getY());
    }
    BaseStatusSignal.refreshAll(linearAccelSignals);
    double lx =
        subtractGravityMetersPerSecondSquared(
            accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble());
    double ly =
        subtractGravityMetersPerSecondSquared(
            accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble());
    double lz =
        subtractGravityMetersPerSecondSquared(
            accelerationZSignal.getValueAsDouble(), gravityVectorZSignal.getValueAsDouble());
    return new Translation2d(r00 * lx + r01 * ly + r02 * lz, r10 * lx + r11 * ly + r12 * lz);
  }

  /**
   * Refreshes all six accelerometer/gravity signals in one batch and returns the full 3D
   * gravity-compensated, mount-pose-rotated linear acceleration in the robot frame, in meters per
   * second squared.
   *
   * @return robot-frame 3D linear acceleration {@code (ax, ay, az)}, in meters per second squared
   */
  public Translation3d getLinearAcceleration3dMetersPerSecondSquared() {
    if (simAccelDevice != null) {
      return readSimulatedLinearAcceleration3d();
    }
    BaseStatusSignal.refreshAll(linearAccelSignals);
    double lx =
        subtractGravityMetersPerSecondSquared(
            accelerationXSignal.getValueAsDouble(), gravityVectorXSignal.getValueAsDouble());
    double ly =
        subtractGravityMetersPerSecondSquared(
            accelerationYSignal.getValueAsDouble(), gravityVectorYSignal.getValueAsDouble());
    double lz =
        subtractGravityMetersPerSecondSquared(
            accelerationZSignal.getValueAsDouble(), gravityVectorZSignal.getValueAsDouble());
    return new Translation3d(
        r00 * lx + r01 * ly + r02 * lz,
        r10 * lx + r11 * ly + r12 * lz,
        r20 * lx + r21 * ly + r22 * lz);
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
