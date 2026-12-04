// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.hal.SimDevice;
import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;
import org.junit.jupiter.api.Test;

class OverPigeonSimAccelTest {
  @Test
  void simAccelDeviceNameMatchesWpiEmulatorPigeon2Rule() {
    assertEquals("CANGyro:Pigeon 2 (v6)[13]/Accel", PigeonMath.simAccelDeviceName(13));
  }

  @Test
  void subtractChassisGravityReturnsNaNWhenUnpopulated() {
    Translation3d unmapped = PigeonMath.subtractChassisGravity(0.0, 0.0, 0.0, 0.0, 0.0);
    assertTrue(Double.isNaN(unmapped.getX()));
    assertTrue(Double.isNaN(unmapped.getY()));
    assertTrue(Double.isNaN(unmapped.getZ()));
  }

  @Test
  void subtractChassisGravityRemoves3dGravityForTiltedChassis() {
    double g = PigeonMath.kStandardGravityMetersPerSecondSquared;
    double pitchRad = Math.toRadians(10.0);
    double rollRad = Math.toRadians(-7.0);

    // Proper acceleration at linear accel (3.0, 1.5, -0.4) m/s^2: a_proper = a_lin + R^T * [0,0,g]
    double gx = -g * Math.sin(pitchRad);
    double gy = g * Math.cos(pitchRad) * Math.sin(rollRad);
    double gz = g * Math.cos(pitchRad) * Math.cos(rollRad);

    Translation3d lin =
        PigeonMath.subtractChassisGravity(3.0 + gx, 1.5 + gy, -0.4 + gz, rollRad, pitchRad);
    assertEquals(3.0, lin.getX(), 1e-6);
    assertEquals(1.5, lin.getY(), 1e-6);
    assertEquals(-0.4, lin.getZ(), 1e-6);
  }

  @Test
  void companionSimDeviceCanBeCreatedAndDrivenThroughHal() {
    HAL.initialize(500, 0);
    String name = PigeonMath.simAccelDeviceName(42);
    try (SimDevice dev = SimDevice.create(name)) {
      assertNotNull(dev);
      SimDouble ax = dev.createDouble("accelX", SimDevice.Direction.kInput, 0.0);
      SimDouble ay = dev.createDouble("accelY", SimDevice.Direction.kInput, 0.0);
      SimDouble az = dev.createDouble("accelZ", SimDevice.Direction.kInput, 0.0);

      SimDeviceSim sim = new SimDeviceSim(name);
      sim.getDouble("accelX").set(2.25);
      sim.getDouble("accelY").set(-1.10);
      sim.getDouble("accelZ").set(PigeonMath.kStandardGravityMetersPerSecondSquared);

      Translation3d lin = PigeonMath.subtractChassisGravity(ax.get(), ay.get(), az.get(), 0.0, 0.0);
      assertEquals(2.25, lin.getX(), 1e-6);
      assertEquals(-1.10, lin.getY(), 1e-6);
      assertEquals(0.0, lin.getZ(), 1e-6);
    }
  }
}
