// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.hal.SimDevice;
import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;
import org.junit.jupiter.api.Test;

/**
 * Direct interface tests for {@link OverPigeon} across the {@link PigeonIO} seam: mount-pose
 * rotation caching, 3D gravity subtraction, simulation accelerometer channel, and heading helpers.
 */
class OverPigeonTest {
  private static final double kG = OverPigeon.kStandardGravityMetersPerSecondSquared;
  private static final double kEps = 1e-9;

  private static final class FakePigeonIO implements PigeonIO {
    final CANBus bus = new CANBus("TestBus");
    MountPoseConfigs storedMountPose = new MountPoseConfigs();
    boolean mountPoseReadSucceeds = true;
    boolean applyConfigSucceeds = true;
    boolean simAccelActive = false;
    boolean connected = true;

    double accelXGs;
    double accelYGs;
    double accelZGs;
    double gravityXGs;
    double gravityYGs;
    double gravityZGs;

    double simProperAxMps2;
    double simProperAyMps2;
    double simProperAzMps2;
    double yawDeg;
    double pitchDeg;
    double rollDeg;
    double latencyCompYawDeg;
    double angularVelZDegPerSec;
    Pigeon2Configuration lastAppliedConfig;

    void setRawAccel(double ax, double ay, double az, double gx, double gy, double gz) {
      this.accelXGs = ax;
      this.accelYGs = ay;
      this.accelZGs = az;
      this.gravityXGs = gx;
      this.gravityYGs = gy;
      this.gravityZGs = gz;
    }

    @Override
    public boolean hasSimAccelChannel() {
      return simAccelActive;
    }

    @Override
    public void refreshLinearAccelSignals() {}

    @Override
    public void readCachedSimAccel(SimAccelSample out) {
      out.properAccelXMps2 = simProperAxMps2;
      out.properAccelYMps2 = simProperAyMps2;
      out.properAccelZMps2 = simProperAzMps2;
      out.rollDeg = rollDeg;
      out.pitchDeg = pitchDeg;
    }

    @Override
    public void readCachedLinearAccelSignals(AccelSample out) {
      out.accelXGs = accelXGs;
      out.accelYGs = accelYGs;
      out.accelZGs = accelZGs;
      out.gravityXGs = gravityXGs;
      out.gravityYGs = gravityYGs;
      out.gravityZGs = gravityZGs;
    }

    @Override
    public double getLatencyCompensatedYawDegrees() {
      return latencyCompYawDeg;
    }

    @Override
    public double getCachedAngularVelocityZDegreesPerSecond() {
      return angularVelZDegPerSec;
    }

    @Override
    public double refreshAngularVelocityZDegreesPerSecond() {
      return angularVelZDegPerSec;
    }

    @Override
    public double getYawDegrees() {
      return yawDeg;
    }

    @Override
    public double getPitchDegrees() {
      return pitchDeg;
    }

    @Override
    public double getRollDegrees() {
      return rollDeg;
    }

    @Override
    public void setYawDegrees(double yawDegrees) {
      this.yawDeg = yawDegrees;
    }

    @Override
    public boolean isConnected() {
      return connected;
    }

    @Override
    public boolean applyConfig(Pigeon2Configuration config) {
      if (!applyConfigSucceeds) {
        return false;
      }
      this.lastAppliedConfig = config;
      this.storedMountPose = config.MountPose;
      return true;
    }

    @Override
    public boolean readMountPose(MountPoseConfigs out) {
      if (!mountPoseReadSucceeds) {
        return false;
      }
      out.MountPoseYaw = storedMountPose.MountPoseYaw;
      out.MountPosePitch = storedMountPose.MountPosePitch;
      out.MountPoseRoll = storedMountPose.MountPoseRoll;
      return true;
    }

    @Override
    public BaseStatusSignal[] getOdometrySignals() {
      return new BaseStatusSignal[0];
    }

    @Override
    public BaseStatusSignal[] getChassisSignals() {
      return new BaseStatusSignal[0];
    }

    @Override
    public CANBus getCanBus() {
      return bus;
    }
  }

  @Test
  void readsStoredMountPoseOnConstructionAndCancelsTiltedGravity() {
    FakePigeonIO io = new FakePigeonIO();
    // Flat mount, tilted on a ramp (gravity [0.25, -0.10, 0.963] g) with (+0.5, -0.2, 0) g linear.
    io.setRawAccel(0.25 + 0.5, -0.10 - 0.2, 0.963, 0.25, -0.10, 0.963);

    OverPigeon pigeon = new OverPigeon(13, io.bus, io);
    Translation3d out3d = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    Translation2d out2d = pigeon.getLinearAccelerationMetersPerSecondSquared();

    assertEquals(0.5 * kG, out3d.getX(), kEps);
    assertEquals(-0.2 * kG, out3d.getY(), kEps);
    assertEquals(0.0, out3d.getZ(), kEps);
    assertEquals(0.5 * kG, out2d.getX(), kEps);
    assertEquals(-0.2 * kG, out2d.getY(), kEps);
    assertEquals(0.5 * kG, pigeon.getLinearAccelerationXMetersPerSecondSquared(), kEps);
    assertEquals(-0.2 * kG, pigeon.getLinearAccelerationYMetersPerSecondSquared(), kEps);
  }

  @Test
  void yawPitchRollAndCompoundMountsRotateSignalsIntoRobotFrame() {
    FakePigeonIO io = new FakePigeonIO();
    OverPigeon pigeon = new OverPigeon(13, io.bus, io);

    // Arrow left (MountPoseYaw = -90): forward +1 g reads as accelY = -1 g on Pigeon.
    pigeon.setCachedMountPose(new MountPoseConfigs().withMountPoseYaw(-90.0));
    io.setRawAccel(0.0, -1.0, 1.0, 0.0, 0.0, 1.0);
    assertEquals(1.0 * kG, pigeon.getLinearAccelerationXMetersPerSecondSquared(), kEps);
    assertEquals(0.0, pigeon.getLinearAccelerationYMetersPerSecondSquared(), kEps);

    // X-up mount (MountPosePitch = +90): +X_pigeon = +Z_robot, -Z_pigeon = +X_robot.
    pigeon.setCachedMountPose(new MountPoseConfigs().withMountPosePitch(90.0));
    io.setRawAccel(1.0, 0.3, -0.8, 1.0, 0.0, 0.0);
    Translation3d xUp = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    assertEquals(0.8 * kG, xUp.getX(), kEps);
    assertEquals(0.3 * kG, xUp.getY(), kEps);
    assertEquals(0.0, xUp.getZ(), kEps);

    // Upside-down mount (MountPoseRoll = 180) via configure(...).
    Pigeon2Configuration cfg = new Pigeon2Configuration();
    cfg.MountPose.withMountPoseRoll(180.0);
    assertTrue(pigeon.configure(cfg));
    io.setRawAccel(0.4, -0.6, -1.0, 0.0, 0.0, -1.0);
    Translation3d upsideDown = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    assertEquals(0.4 * kG, upsideDown.getX(), kEps);
    assertEquals(0.6 * kG, upsideDown.getY(), kEps);
    assertEquals(0.0, upsideDown.getZ(), kEps);

    // Arbitrary compound mount with simultaneous robot tilt.
    MountPoseConfigs skewed =
        new MountPoseConfigs()
            .withMountPoseYaw(125.0)
            .withMountPosePitch(-22.0)
            .withMountPoseRoll(35.0);
    pigeon.setCachedMountPose(skewed);
    Rotation3d robotToPigeon = OverPigeon.mountPoseToRobotRotation(skewed).unaryMinus();
    Translation3d trueRobotAccelMps2 = new Translation3d(3.4, -1.9, 0.2);
    Translation3d gravityRobotGs = new Translation3d(0.18, -0.12, 0.976);
    Translation3d rawAccelPigeonGs =
        trueRobotAccelMps2
            .div(kG)
            .rotateBy(robotToPigeon)
            .plus(gravityRobotGs.rotateBy(robotToPigeon));
    Translation3d gravityPigeonGs = gravityRobotGs.rotateBy(robotToPigeon);

    io.setRawAccel(
        rawAccelPigeonGs.getX(),
        rawAccelPigeonGs.getY(),
        rawAccelPigeonGs.getZ(),
        gravityPigeonGs.getX(),
        gravityPigeonGs.getY(),
        gravityPigeonGs.getZ());
    Translation3d recovered = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    assertEquals(trueRobotAccelMps2.getX(), recovered.getX(), kEps);
    assertEquals(trueRobotAccelMps2.getY(), recovered.getY(), kEps);
    assertEquals(trueRobotAccelMps2.getZ(), recovered.getZ(), kEps);
  }

  @Test
  void simAccelChannelSubtractsTiltedGravityAndReturnsNaNWhenUnpopulated() {
    FakePigeonIO io = new FakePigeonIO();
    io.simAccelActive = true;
    OverPigeon pigeon = new OverPigeon(13, io.bus, io);

    // Unpopulated channel (all zeros) returns NaN so callers fall back cleanly.
    Translation3d unmapped = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    assertTrue(Double.isNaN(unmapped.getX()));
    assertTrue(Double.isNaN(unmapped.getY()));
    assertTrue(Double.isNaN(unmapped.getZ()));

    // Tilted chassis proper acceleration subtracts 3D gravity accurately.
    io.pitchDeg = 10.0;
    io.rollDeg = -7.0;
    double pitchRad = Units.degreesToRadians(10.0);
    double rollRad = Units.degreesToRadians(-7.0);
    double gx = -kG * Math.sin(pitchRad);
    double gy = kG * Math.cos(pitchRad) * Math.sin(rollRad);
    double gz = kG * Math.cos(pitchRad) * Math.cos(rollRad);
    io.simProperAxMps2 = 3.0 + gx;
    io.simProperAyMps2 = 1.5 + gy;
    io.simProperAzMps2 = -0.4 + gz;

    Translation3d lin = pigeon.getLinearAcceleration3dMetersPerSecondSquared();
    assertEquals(3.0, lin.getX(), 1e-6);
    assertEquals(1.5, lin.getY(), 1e-6);
    assertEquals(-0.4, lin.getZ(), 1e-6);
  }

  @Test
  void companionSimDeviceNameAndHalChannelWorkAndHeadingHelpersDelegateCleanly() {
    assertEquals("CANGyro:Pigeon 2 (v6)[13]/Accel", OverPigeon.simAccelDeviceName(13));

    HAL.initialize(500, 0);
    String name = OverPigeon.simAccelDeviceName(42);
    try (SimDevice dev = SimDevice.create(name)) {
      assertNotNull(dev);
      SimDouble ax = dev.createDouble("accelX", SimDevice.Direction.kInput, 0.0);
      SimDouble ay = dev.createDouble("accelY", SimDevice.Direction.kInput, 0.0);
      SimDouble az = dev.createDouble("accelZ", SimDevice.Direction.kInput, 0.0);

      SimDeviceSim sim = new SimDeviceSim(name);
      sim.getDouble("accelX").set(2.25);
      sim.getDouble("accelY").set(-1.10);
      sim.getDouble("accelZ").set(kG);

      Translation3d lin = OverPigeon.subtractChassisGravity(ax.get(), ay.get(), az.get(), 0.0, 0.0);
      assertEquals(2.25, lin.getX(), 1e-6);
      assertEquals(-1.10, lin.getY(), 1e-6);
      assertEquals(0.0, lin.getZ(), 1e-6);
    }

    FakePigeonIO io = new FakePigeonIO();
    io.latencyCompYawDeg = 42.5;
    io.angularVelZDegPerSec = 90.0;
    OverPigeon pigeon = new OverPigeon(13, io.bus, io);

    assertEquals(42.5, pigeon.getLatencyCompensatedRotation2d().getDegrees(), kEps);
    assertEquals(Math.PI / 2.0, pigeon.getCachedAngularVelocityZRadiansPerSecond(), kEps);
    assertEquals(Math.PI / 2.0, pigeon.getAngularVelocityZRadiansPerSecond(), kEps);

    pigeon.setYaw(120.0);
    assertEquals(120.0, pigeon.getRotation2d().getDegrees(), kEps);
    pigeon.reset();
    assertEquals(0.0, pigeon.getYawDegrees(), kEps);

    io.connected = false;
    assertFalse(pigeon.isConnected());
    pigeon.updateConnectionAlert();
  }

  @Test
  void configureTracksConfigAppliedStateAcrossFailureAndRecovery() {
    HAL.initialize(500, 0);
    FakePigeonIO io = new FakePigeonIO();
    try (OverPigeon pigeon = new OverPigeon(105, io.bus, io)) {
      assertTrue(pigeon.isConfigApplied());

      io.applyConfigSucceeds = false;
      assertFalse(pigeon.configure(new Pigeon2Configuration()));
      assertFalse(pigeon.isConfigApplied());

      io.applyConfigSucceeds = true;
      assertTrue(pigeon.configure(new Pigeon2Configuration()));
      assertTrue(pigeon.isConfigApplied());
    }
  }
}
