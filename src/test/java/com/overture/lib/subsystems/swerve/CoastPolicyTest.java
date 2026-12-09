// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

class CoastPolicyTest {
  @Test
  void automaticCoastsAfterStandstillDwellStaysCoastingOnPushAndBrakesOnEnable() {
    CoastPolicy policy = new CoastPolicy();
    assertEquals(CoastRequest.AUTOMATIC, policy.getRequest());

    // Moving while disabled keeps brake active.
    for (int i = 0; i < 40; i++) {
      assertFalse(policy.update(false, 0.5, 0.0, 0.0, 0.02));
    }

    // Stopped for 0.48 s is still brake.
    for (int i = 0; i < 24; i++) {
      assertFalse(policy.update(false, 0.0, 0.0, 0.0, 0.02));
    }
    // Crossing 0.50 s switches to coast.
    assertTrue(policy.update(false, 0.0, 0.0, 0.0, 0.02));
    assertTrue(policy.isCoasting());

    // Pushing the robot while disabled keeps it coasting (does not re-engage brake).
    assertTrue(policy.update(false, 1.2, 0.0, 0.5, 0.02));

    // Enabling immediately restores brake.
    assertFalse(policy.update(true, 0.0, 0.0, 0.0, 0.02));
    assertFalse(policy.isCoasting());
  }

  @Test
  void alwaysBrakeAndAlwaysCoastRespectEnabledSafetyInvariant() {
    CoastPolicy policy = new CoastPolicy();
    policy.setRequest(CoastRequest.ALWAYS_BRAKE);
    for (int i = 0; i < 50; i++) {
      assertFalse(policy.update(false, 0.0, 0.0, 0.0, 0.02));
    }

    policy.setRequest(CoastRequest.ALWAYS_COAST);
    assertTrue(policy.update(false, 2.0, 0.0, 0.0, 0.02));
    assertFalse(policy.update(true, 0.0, 0.0, 0.0, 0.02));
  }

  @Test
  void disabledPoseEstimatorInflatesOdometryNoiseAndSnapsFasterToVision() {
    SwerveDriveKinematics kin =
        new SwerveDriveKinematics(
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3));
    SwerveModulePosition[] zero = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    SlipAwarePoseEstimator enabledEst =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, zero, new Pose2d());
    SlipAwarePoseEstimator disabledEst =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, zero, new Pose2d());
    disabledEst.setDisabled(true);

    for (int i = 1; i <= 15; i++) {
      double t = i * 0.02;
      enabledEst.updateWithTime(t, Rotation2d.kZero, zero, 0.0, 0.0);
      disabledEst.updateWithTime(t, Rotation2d.kZero, zero, 0.0, 0.0);
    }
    assertTrue(disabledEst.getPositionStdDevMeters() > enabledEst.getPositionStdDevMeters() * 2.5);

    VisionMeasurement startTag =
        new VisionMeasurement(
            new Pose2d(0.40, 0.0, Rotation2d.kZero),
            0.28,
            0,
            new Transform2d(),
            2,
            2.0,
            0.05,
            new Translation2d(2.0, 0.0),
            true,
            0.0,
            1.0);
    enabledEst.addVisionMeasurement(startTag);
    disabledEst.addVisionMeasurement(startTag);
    assertTrue(
        disabledEst.getEstimatedPosition().getX() > enabledEst.getEstimatedPosition().getX());
  }
}
