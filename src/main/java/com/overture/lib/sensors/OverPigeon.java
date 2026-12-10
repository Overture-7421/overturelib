// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.overture.lib.utils.PhoenixUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import java.util.Objects;

/**
 * Inertial sensor module wrapping a CTRE Pigeon 2 behind {@link PigeonIO}, providing driver-station
 * disconnect alerts, latency-compensated heading, and gravity-compensated, mount-pose-rotated
 * robot-frame linear acceleration.
 *
 * <p>Phoenix 6 applies {@link MountPoseConfigs} to {@code Yaw/Pitch/Roll} and {@code
 * AngularVelocity*World}, but reports {@code AccelerationX/Y/Z} and {@code GravityVectorX/Y/Z} in
 * the Pigeon's own case axes with gravity included. {@link OverPigeon} reads {@link
 * MountPoseConfigs} on construction, subtracts the 3D gravity vector, and rotates the resulting
 * linear acceleration into the robot's coordinate frame (+X forward, +Y left, +Z up).
 */
public class OverPigeon implements AutoCloseable {
  /** Standard gravity in meters per second squared ({@code 9.80665 m/s^2}). */
  public static final double kStandardGravityMetersPerSecondSquared = 9.80665;

  private final PigeonIO io;
  private final Alert isConnectedAlert;
  private final Alert configFailedAlert;
  private final PigeonIO.AccelSample accelSample = new PigeonIO.AccelSample();
  private final PigeonIO.SimAccelSample simAccelSample = new PigeonIO.SimAccelSample();
  private boolean configApplied = true;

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
   * Constructs an {@code OverPigeon} on the default RIO CAN bus and reads its stored {@link
   * MountPoseConfigs} from the device. Use this for a Pigeon 2 wired to the RIO CAN bus when not
   * relying on {@code SwerveChassisConfig.Builder#pigeonId(int)}.
   *
   * @param deviceId the CAN ID of the Pigeon 2
   */
  public OverPigeon(int deviceId) {
    this(deviceId, new CANBus(""));
  }

  /**
   * Constructs an {@code OverPigeon} on the specified CAN bus and reads its stored {@link
   * MountPoseConfigs} from the device. Use this when constructing a Pigeon 2 on a CANivore to pass
   * into {@code SwerveChassisConfig.Builder#pigeon(OverPigeon)} or another subsystem.
   *
   * @param deviceId the CAN ID of the Pigeon 2
   * @param canbus the CAN bus the Pigeon lives on
   */
  public OverPigeon(int deviceId, CANBus canbus) {
    this(deviceId, canbus, new PhoenixPigeonIO(deviceId, canbus));
  }

  /**
   * Constructs an {@code OverPigeon}, applies {@code config} to the device, and caches its {@link
   * MountPoseConfigs} so robot-frame acceleration rotation matches how the sensor is mounted. Use
   * this when you want mount pose or gyro trim applied in code rather than only in Phoenix Tuner X.
   *
   * @param deviceId the CAN ID of the Pigeon 2
   * @param canbus the CAN bus the Pigeon lives on
   * @param config full Phoenix 6 configuration to apply to the Pigeon
   */
  public OverPigeon(int deviceId, CANBus canbus, Pigeon2Configuration config) {
    this(deviceId, canbus);
    configure(config);
  }

  /** Package-private constructor injecting a {@link PigeonIO} seam for unit tests. */
  OverPigeon(int deviceId, CANBus canbus, PigeonIO io) {
    this.io = Objects.requireNonNull(io, "io");
    String busLabel = PhoenixUtil.formatBusLabel(canbus);
    this.isConnectedAlert =
        new Alert(
            "Devices",
            "Pigeon-"
                + deviceId
                + busLabel
                + ": "
                + "Pigeon "
                + deviceId
                + busLabel
                + " is not connected",
            Alert.AlertType.kWarning);
    this.configFailedAlert =
        new Alert(
            "Devices",
            "Pigeon " + deviceId + busLabel + " failed to apply configuration",
            Alert.AlertType.kError);
    refreshMountPose();
  }

  /**
   * Applies {@code config} to the Pigeon 2, latches an error-level Driver Station alert if the
   * write fails, and updates the cached {@link MountPoseConfigs} rotation matrix. Call during
   * initialization (not in a periodic loop) if you change mount pose or gyro settings from code.
   *
   * @param config full Pigeon 2 configuration to apply
   * @return {@code true} if the device accepted the configuration
   */
  public boolean configure(Pigeon2Configuration config) {
    Objects.requireNonNull(config, "config");
    boolean ok = io.applyConfig(config);
    configApplied = ok;
    configFailedAlert.set(!ok);
    setCachedMountPose(config.MountPose);
    return ok;
  }

  /**
   * Returns whether the most recent {@link #configure(Pigeon2Configuration)} call succeeded (or
   * {@code true} if no explicit code configuration has been applied).
   *
   * @return {@code true} when no Pigeon 2 configuration failure is active
   */
  public boolean isConfigApplied() {
    return configApplied;
  }

  /**
   * Returns whether the Pigeon 2 is currently responding on CAN. Use this to detect a lost gyro
   * connection before trusting heading or tilt readings.
   *
   * @return {@code true} when the device is connected and sending frames
   */
  public boolean isConnected() {
    return io.isConnected();
  }

  /**
   * Checks whether the Pigeon 2 is responding on CAN and updates its Driver Station disconnection
   * alert. Call in {@code periodic()} only if you manage a standalone {@code OverPigeon}; {@code
   * SwerveChassis} already calls this automatically.
   */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }

  /**
   * Releases the underlying Driver Station alert resources. Use this during test teardown or when
   * disposing of a temporary {@code OverPigeon} instance.
   */
  @Override
  public void close() {
    isConnectedAlert.close();
    configFailedAlert.close();
  }

  /**
   * Reads {@link MountPoseConfigs} from the Pigeon 2 over CAN and updates the cached
   * Pigeon-to-robot rotation matrix. Called automatically on construction; only call manually
   * outside a periodic loop if mount settings were changed externally.
   *
   * @return {@code true} if the config read succeeded; {@code false} if the device did not respond
   */
  public final boolean refreshMountPose() {
    MountPoseConfigs mountPose = new MountPoseConfigs();
    if (io.readMountPose(mountPose)) {
      setCachedMountPose(mountPose);
      return true;
    }
    return false;
  }

  /**
   * Updates the cached Pigeon-to-robot rotation matrix directly from {@code mountPose} without
   * performing a CAN read. Use this in tests or when applying a known mount pose already held in
   * memory.
   *
   * @param mountPose mount pose configuration describing the Pigeon's physical orientation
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
   * Use this when transforming raw Pigeon-frame sensor vectors into robot coordinates.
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
   * {@code g}) into gravity-compensated linear acceleration in {@code m/s^2}. Use this when
   * processing individual raw Pigeon accelerometer axes offline or in unit tests.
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
   * forward, +Y left, +Z up), in {@code m/s^2}. Use this to convert logged raw Pigeon readings into
   * robot-frame linear acceleration without a live device.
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
   * Returns the HAL {@link edu.wpi.first.hal.SimDevice} name used in simulation to receive
   * chassis-frame proper acceleration ({@code accelX}, {@code accelY}, {@code accelZ} in {@code
   * m/s^2}) on the same mapped {@code phoenix6/pigeon2} device. Use this in physics simulators that
   * inject simulated accelerometer readings into {@code OverPigeon}.
   *
   * @param deviceId CAN ID of the Pigeon 2
   * @return companion HAL SimDevice name
   */
  public static String simAccelDeviceName(int deviceId) {
    return "CANGyro:Pigeon 2 (v6)[" + deviceId + "]/Accel";
  }

  /**
   * Subtracts 3D gravity from chassis-frame proper acceleration (in {@code m/s^2}) using robot roll
   * and pitch (in radians), returning {@code (NaN, NaN, NaN)} if the proper-acceleration magnitude
   * is below {@code 1 m/s^2} (an unpopulated simulator channel). Used internally for simulated IMU
   * acceleration and available for offline simulation math.
   *
   * @param axMps2 chassis-frame proper X acceleration in {@code m/s^2}
   * @param ayMps2 chassis-frame proper Y acceleration in {@code m/s^2}
   * @param azMps2 chassis-frame proper Z acceleration in {@code m/s^2}
   * @param rollRad robot roll angle in radians
   * @param pitchRad robot pitch angle in radians
   * @return gravity-compensated chassis-frame linear acceleration in {@code m/s^2}
   */
  public static Translation3d subtractChassisGravity(
      double axMps2, double ayMps2, double azMps2, double rollRad, double pitchRad) {
    return ImuGravityMath.subtractChassisGravity(
        axMps2, ayMps2, azMps2, rollRad, pitchRad, kStandardGravityMetersPerSecondSquared);
  }

  /**
   * Refreshes accelerometer and gravity signals from CAN and returns forward (+X) robot-frame
   * linear acceleration in {@code m/s^2}. Use this for one-off forward impact or surge checks.
   *
   * @return gravity-compensated forward linear acceleration in {@code m/s^2}
   */
  public double getLinearAccelerationXMetersPerSecondSquared() {
    io.refreshLinearAccelSignals();
    return getCachedLinearAcceleration3dMetersPerSecondSquared().getX();
  }

  /**
   * Refreshes accelerometer and gravity signals from CAN and returns leftward (+Y) robot-frame
   * linear acceleration in {@code m/s^2}. Use this for one-off lateral impact or cornering checks.
   *
   * @return gravity-compensated leftward linear acceleration in {@code m/s^2}
   */
  public double getLinearAccelerationYMetersPerSecondSquared() {
    io.refreshLinearAccelSignals();
    return getCachedLinearAcceleration3dMetersPerSecondSquared().getY();
  }

  /**
   * Refreshes accelerometer and gravity signals in one CAN batch and returns planar (X, Y)
   * robot-frame linear acceleration in {@code m/s^2}. Use this when feeding a {@link
   * com.overture.lib.subsystems.swerve.CollisionDetector} or slip check outside the chassis loop.
   *
   * @return gravity-compensated planar linear acceleration in {@code m/s^2}
   */
  public Translation2d getLinearAccelerationMetersPerSecondSquared() {
    io.refreshLinearAccelSignals();
    return getCachedLinearAccelerationMetersPerSecondSquared();
  }

  /**
   * Returns planar (X, Y) robot-frame linear acceleration in {@code m/s^2} from the most recently
   * refreshed signals without triggering another CAN read. Use this right after refreshing {@link
   * #getChassisSignals()} in a batched loop.
   *
   * @return cached planar linear acceleration in {@code m/s^2}
   */
  public Translation2d getCachedLinearAccelerationMetersPerSecondSquared() {
    Translation3d lin = getCachedLinearAcceleration3dMetersPerSecondSquared();
    return new Translation2d(lin.getX(), lin.getY());
  }

  /**
   * Refreshes accelerometer and gravity signals in one CAN batch and returns full 3D robot-frame
   * linear acceleration in {@code m/s^2}. Use this when vertical (+Z) jolts such as driving over a
   * bump or landing from a climb also matter.
   *
   * @return gravity-compensated 3D linear acceleration in {@code m/s^2}
   */
  public Translation3d getLinearAcceleration3dMetersPerSecondSquared() {
    io.refreshLinearAccelSignals();
    return getCachedLinearAcceleration3dMetersPerSecondSquared();
  }

  /**
   * Returns full 3D robot-frame linear acceleration in {@code m/s^2} from the most recently
   * refreshed signals without triggering another CAN read. Use this after a batched refresh when
   * avoiding duplicate CAN calls.
   *
   * @return cached 3D linear acceleration in {@code m/s^2}
   */
  public Translation3d getCachedLinearAcceleration3dMetersPerSecondSquared() {
    if (io.hasSimAccelChannel()) {
      io.readCachedSimAccel(simAccelSample);
      double rollRad = Units.degreesToRadians(simAccelSample.rollDeg);
      double pitchRad = Units.degreesToRadians(simAccelSample.pitchDeg);
      return subtractChassisGravity(
          simAccelSample.properAccelXMps2,
          simAccelSample.properAccelYMps2,
          simAccelSample.properAccelZMps2,
          rollRad,
          pitchRad);
    }
    io.readCachedLinearAccelSignals(accelSample);
    double lx = subtractGravityMetersPerSecondSquared(accelSample.accelXGs, accelSample.gravityXGs);
    double ly = subtractGravityMetersPerSecondSquared(accelSample.accelYGs, accelSample.gravityYGs);
    double lz = subtractGravityMetersPerSecondSquared(accelSample.accelZGs, accelSample.gravityZGs);
    return new Translation3d(
        r00 * lx + r01 * ly + r02 * lz,
        r10 * lx + r11 * ly + r12 * lz,
        r20 * lx + r21 * ly + r22 * lz);
  }

  /**
   * Refreshes and returns the current yaw angle in degrees (counter-clockwise positive). Use this
   * when logging or displaying raw gyro heading in degrees.
   *
   * @return yaw angle in degrees
   */
  public double getYawDegrees() {
    return io.getYawDegrees();
  }

  /**
   * Refreshes and returns the current pitch angle in degrees. Use this for ramp/climb balancing,
   * bump detection, or anti-tip triggers.
   *
   * @return pitch angle in degrees
   */
  public double getPitchDegrees() {
    return io.getPitchDegrees();
  }

  /**
   * Returns cached chassis pitch angle in degrees from the most recent batched refresh without
   * performing an extra CAN read. Use this inside high-rate odometry loops after refreshing {@link
   * #getChassisSignals()}.
   *
   * @return cached pitch angle in degrees
   */
  public double getCachedPitchDegrees() {
    return io.getCachedPitchDegrees();
  }

  /**
   * Returns cached chassis roll angle in degrees from the most recent batched refresh without
   * performing an extra CAN read. Use this inside high-rate odometry loops after refreshing {@link
   * #getChassisSignals()}.
   *
   * @return cached roll angle in degrees
   */
  public double getCachedRollDegrees() {
    return io.getCachedRollDegrees();
  }

  /**
   * Refreshes and returns the current roll angle in degrees. Use this for sideways tip detection or
   * level-climb checks.
   *
   * @return roll angle in degrees
   */
  public double getRollDegrees() {
    return io.getRollDegrees();
  }

  /**
   * Refreshes and returns the current robot heading as a {@link Rotation2d}. Use this when passing
   * heading to WPILib geometry or pose estimators outside the chassis batched loop.
   *
   * @return current heading
   */
  public Rotation2d getRotation2d() {
    return Rotation2d.fromDegrees(io.getYawDegrees());
  }

  /**
   * Sets the Pigeon 2's yaw angle to {@code yawDegrees}. Use this when manually aligning the raw
   * gyro heading; for drivetrain pose resets during a match, prefer {@code
   * SwerveChassis.resetHeading(double)} so odometry stays synchronized.
   *
   * @param yawDegrees new yaw angle in degrees
   */
  public void setYaw(double yawDegrees) {
    io.setYawDegrees(yawDegrees);
  }

  /**
   * Resets the Pigeon 2's yaw angle to {@code 0.0} degrees. Use this for standalone gyro zeroing;
   * for a swerve drivetrain, prefer {@code SwerveChassis.resetHeading()}.
   */
  public void reset() {
    io.setYawDegrees(0.0);
  }

  /**
   * Refreshes and returns the mount-calibrated yaw angular velocity about the world Z axis, in
   * radians per second (counter-clockwise positive). Use this for spin-rate checks or turret
   * feedforward when not inside a batched chassis refresh.
   *
   * @return yaw angular velocity in rad/s
   */
  public double getAngularVelocityZRadiansPerSecond() {
    return Units.degreesToRadians(io.refreshAngularVelocityZDegreesPerSecond());
  }

  /**
   * Returns the CAN bus this Pigeon 2 lives on. Used by {@code PhoenixDrivetrainIO} to batch
   * signals sharing the same bus.
   *
   * @return CAN bus handle
   */
  public CANBus getCanBus() {
    return io.getCanBus();
  }

  /**
   * Returns the 200 Hz yaw and world-Z angular velocity signals for batched CAN refreshes. Use this
   * when combining Pigeon odometry signals with motor signals in one {@link
   * BaseStatusSignal#refreshAll(BaseStatusSignal...)} call.
   *
   * @return array containing the yaw and yaw-rate status signals
   */
  public BaseStatusSignal[] getOdometrySignals() {
    return io.getOdometrySignals();
  }

  /**
   * Returns all chassis-relevant signals (yaw, yaw-rate, and linear acceleration or simulation tilt
   * sources) for a single batched {@link BaseStatusSignal#refreshAll(BaseStatusSignal...)} pass.
   * Used by {@code PhoenixDrivetrainIO} each control loop.
   *
   * @return array of all status signals needed by the chassis loop
   */
  public BaseStatusSignal[] getChassisSignals() {
    return io.getChassisSignals();
  }

  /**
   * Returns the latency-compensated heading from the most recently refreshed yaw and yaw-rate
   * signals without performing a CAN read. Use this right after refreshing {@link
   * #getOdometrySignals()} or {@link #getChassisSignals()} for accurate high-speed heading.
   *
   * @return latency-compensated robot heading
   */
  public Rotation2d getLatencyCompensatedRotation2d() {
    return Rotation2d.fromDegrees(io.getLatencyCompensatedYawDegrees());
  }

  /**
   * Returns the cached world-Z angular velocity in rad/s from the most recent batched refresh
   * without performing a CAN read. Use this after refreshing {@link #getOdometrySignals()} or
   * {@link #getChassisSignals()}.
   *
   * @return cached yaw angular velocity in rad/s
   */
  public double getCachedAngularVelocityZRadiansPerSecond() {
    return Units.degreesToRadians(io.getCachedAngularVelocityZDegreesPerSecond());
  }
}
