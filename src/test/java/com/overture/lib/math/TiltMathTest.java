// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

class TiltMathTest {
  private static SwerveModulePosition[] forward(double distMeters) {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero)
    };
  }

  @Test
  void tiltMathScalesTranslationAndInflatesNoiseAcrossThresholds() {
    assertEquals(5.0, TiltMath.totalTiltDegrees(3.0, 4.0), 1e-9);
    assertEquals(0.0, TiltMath.totalTiltDegrees(Double.NaN, Double.NaN), 1e-9);

    assertEquals(1.0, TiltMath.translationScale(0.0, 4.0, 25.0), 1e-9);
    assertEquals(1.0, TiltMath.translationScale(4.0, 4.0, 25.0), 1e-9);
    assertEquals(Math.cos(Math.toRadians(14.5)), TiltMath.translationScale(14.5, 4.0, 25.0), 1e-9);
    assertTrue(TiltMath.translationScale(21.5, 4.0, 25.0) < 0.55);
    assertEquals(0.0, TiltMath.translationScale(25.0, 4.0, 25.0), 1e-9);
    assertEquals(0.0, TiltMath.translationScale(40.0, 4.0, 25.0), 1e-9);

    assertEquals(1.0, TiltMath.noiseInflationFactor(4.0, 4.0, 25.0, 4.0), 1e-9);
    assertEquals(2.5, TiltMath.noiseInflationFactor(14.5, 4.0, 25.0, 4.0), 1e-9);
    assertEquals(4.0, TiltMath.noiseInflationFactor(25.0, 4.0, 25.0, 4.0), 1e-9);
  }

  @Test
  void poseEstimatorDeweightsTranslationAndInflatesStdDevUnderTilt() {
    SwerveDriveKinematics kin =
        new SwerveDriveKinematics(
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3));

    SlipAwarePoseEstimator flat =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, forward(0.0), new Pose2d());
    SlipAwarePoseEstimator midTilt =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, forward(0.0), new Pose2d());
    SlipAwarePoseEstimator maxTilt =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, forward(0.0), new Pose2d());

    for (int i = 1; i <= 10; i++) {
      double t = i * 0.02;
      SwerveModulePosition[] pos = forward(i * 0.05);
      Rotation2d yaw = Rotation2d.fromDegrees(i * 1.0);
      flat.updateWithTime(t, yaw, pos, Double.NaN, Double.NaN, 0.0, 0.0);
      midTilt.updateWithTime(t, yaw, pos, Double.NaN, Double.NaN, 14.5, 0.0);
      maxTilt.updateWithTime(t, yaw, pos, Double.NaN, Double.NaN, 25.0, 0.0);
    }

    assertEquals(
        Math.cos(Math.toRadians(14.5)) * flat.getEstimatedPosition().getX(),
        midTilt.getEstimatedPosition().getX(),
        1e-2);
    assertEquals(0.0, maxTilt.getEstimatedPosition().getX(), 1e-9);
    assertEquals(10.0, maxTilt.getEstimatedPosition().getRotation().getDegrees(), 1e-6);
    assertTrue(midTilt.getPositionStdDevMeters() > flat.getPositionStdDevMeters() * 1.2);
    assertTrue(maxTilt.getPositionStdDevMeters() > flat.getPositionStdDevMeters() * 1.5);
  }
}
