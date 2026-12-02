// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.OnboardIMUSim;

class OnboardImuSimIntegrationTest {
  @Test
  void onboardImuYawAndGravityCompensatedAccelerationBehaveCorrectly() {
    HAL.initialize();

    // Reset to unmapped default state (0, 0, 0) and verify AccelerationSource returns NaN.
    OnboardIMUSim.setAccelX(0.0);
    OnboardIMUSim.setAccelY(0.0);
    OnboardIMUSim.setAccelZ(9.80665);
    OnboardIMUSim.setAngleX(0.0);
    OnboardIMUSim.setAngleY(0.0);
    OnboardIMUSim.setAngleZ(0.0);
    OnboardIMUSim.setYaw(0.0);
    OnboardIMUSim.setGyroRateZ(0.0);

    OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
    AccelerationSource src = AccelerationSource.fromOnboardImu(imu);
    Translation2d idle = src.getLinearAccelerationMetersPerSecondSquared();
    assertTrue(Double.isNaN(idle.getX()) && Double.isNaN(idle.getY()));

    // Now drive yaw and gyro rate the exact way wpi-emulator's SimImu does.
    OnboardIMUSim.setAngleZ(1.25);
    OnboardIMUSim.setYaw(1.25);
    OnboardIMUSim.setGyroRateZ(-2.5);

    assertEquals(1.25, imu.getRotation2d().getRadians(), 1e-6);
    assertEquals(1.25, imu.getAngleZ(), 1e-6);
    assertEquals(-2.5, imu.getGyroRateZ(), 1e-6);

    // Simulate a 10-degree nose-up pitch (+thetaY) at rest (world accel = 0, proper accel = R^T *
    // [0,0,+g]):
    // For +pitch about +Y, R^T * [0, 0, g] = [-g * sin(pitch), 0, g * cos(pitch)].
    double pitchRad = Math.toRadians(10.0);
    double g = 9.80665;
    OnboardIMUSim.setAngleX(0.0);
    OnboardIMUSim.setAngleY(pitchRad);
    OnboardIMUSim.setAccelX(-g * Math.sin(pitchRad) + 3.0);
    OnboardIMUSim.setAccelY(1.5);
    OnboardIMUSim.setAccelZ(g * Math.cos(pitchRad));

    Translation2d compensated = src.getLinearAccelerationMetersPerSecondSquared();
    assertEquals(3.0, compensated.getX(), 1e-4);
    assertEquals(1.5, compensated.getY(), 1e-4);
  }
}
