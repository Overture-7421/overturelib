// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import org.junit.jupiter.api.Test;

class OverPigeonMountPoseTest {
  private static final double kG = PigeonMath.kStandardGravityMetersPerSecondSquared;
  private static final double kEps = 1e-9;

  @Test
  void flatDefaultMountCancelsTiltedGravityAndPreservesForwardAndLeftAxes() {
    MountPoseConfigs flat = new MountPoseConfigs();
    // Robot pitched on a ramp (gravity vector [0.25, -0.10, 0.963]) while accelerating +0.5 g
    // forward along robot +X and -0.2 g right along robot -Y:
    Translation3d out =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            0.25 + 0.5, -0.10 - 0.2, 0.963, 0.25, -0.10, 0.963, flat);

    assertEquals(0.5 * kG, out.getX(), kEps);
    assertEquals(-0.2 * kG, out.getY(), kEps);
    assertEquals(0.0, out.getZ(), kEps);
  }

  @Test
  void yawRotatedMountsMapArrowLeftRightAndBackwardIntoRobotFrame() {
    // MountPoseYaw = -90 deg: Pigeon +X arrow points robot LEFT (+Y_robot), so Pigeon -Y points
    // robot FORWARD (+X_robot). Forward +1 g acceleration registers as accelY = -1 g on Pigeon.
    MountPoseConfigs arrowLeft = new MountPoseConfigs().withMountPoseYaw(-90.0);
    Translation3d fwdFromArrowLeft =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            0.0, -1.0, 1.0, 0.0, 0.0, 1.0, arrowLeft);
    assertEquals(1.0 * kG, fwdFromArrowLeft.getX(), kEps);
    assertEquals(0.0, fwdFromArrowLeft.getY(), kEps);
    assertEquals(0.0, fwdFromArrowLeft.getZ(), kEps);

    // MountPoseYaw = +90 deg: Pigeon +X arrow points robot RIGHT (-Y_robot), so Pigeon +Y points
    // robot FORWARD (+X_robot).
    MountPoseConfigs arrowRight = new MountPoseConfigs().withMountPoseYaw(90.0);
    Translation3d fwdFromArrowRight =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            0.0, 1.0, 1.0, 0.0, 0.0, 1.0, arrowRight);
    assertEquals(1.0 * kG, fwdFromArrowRight.getX(), kEps);
    assertEquals(0.0, fwdFromArrowRight.getY(), kEps);

    // MountPoseYaw = 180 deg: Pigeon +X arrow points robot BACKWARD (-X_robot).
    MountPoseConfigs arrowBack = new MountPoseConfigs().withMountPoseYaw(180.0);
    Translation3d fwdFromArrowBack =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            -1.0, 0.0, 1.0, 0.0, 0.0, 1.0, arrowBack);
    assertEquals(1.0 * kG, fwdFromArrowBack.getX(), kEps);
    assertEquals(0.0, fwdFromArrowBack.getY(), kEps);
  }

  @Test
  void xUpPitchAndUpsideDownRollAndCompoundTunerXMountsRotateAllThreeAxesCorrectly() {
    // CTRE CorePigeon2 Javadoc example: "mounted X-up, so MountPosePitch = 90 degrees"
    // (+X_pigeon = +Z_robot, +Y_pigeon = +Y_robot, -Z_pigeon = +X_robot).
    MountPoseConfigs xUp = new MountPoseConfigs().withMountPosePitch(90.0);
    Translation3d fwdFromXUp =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            1.0, 0.3, -0.8, 1.0, 0.0, 0.0, xUp);
    assertEquals(0.8 * kG, fwdFromXUp.getX(), kEps);
    assertEquals(0.3 * kG, fwdFromXUp.getY(), kEps);
    assertEquals(0.0, fwdFromXUp.getZ(), kEps);

    // Upside-down with arrow forward: MountPoseRoll = 180 deg
    // (+X_pigeon = +X_robot, +Y_pigeon = -Y_robot, +Z_pigeon = -Z_robot).
    MountPoseConfigs upsideDown = new MountPoseConfigs().withMountPoseRoll(180.0);
    Translation3d leftFromUpsideDown =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            0.4, -0.6, -1.0, 0.0, 0.0, -1.0, upsideDown);
    assertEquals(0.4 * kG, leftFromUpsideDown.getX(), kEps);
    assertEquals(0.6 * kG, leftFromUpsideDown.getY(), kEps);
    assertEquals(0.0, leftFromUpsideDown.getZ(), kEps);

    // Compound 3-axis Tuner X mount (Yaw = -90, Pitch = 0, Roll = +90):
    // +X_pigeon = +Y_robot, +Y_pigeon = +Z_robot, +Z_pigeon = +X_robot.
    MountPoseConfigs sideways =
        new MountPoseConfigs()
            .withMountPoseYaw(-90.0)
            .withMountPosePitch(0.0)
            .withMountPoseRoll(90.0);
    Translation3d compound =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            0.35, 1.0, 0.75, 0.0, 1.0, 0.0, sideways);
    assertEquals(0.75 * kG, compound.getX(), kEps);
    assertEquals(0.35 * kG, compound.getY(), kEps);
    assertEquals(0.0, compound.getZ(), kEps);
  }

  @Test
  void arbitraryCompoundMountWithSimultaneousRobotTiltRecoversExactRobotLinearAccel() {
    MountPoseConfigs skewed =
        new MountPoseConfigs()
            .withMountPoseYaw(125.0)
            .withMountPosePitch(-22.0)
            .withMountPoseRoll(35.0);
    Rotation3d pigeonToRobot = PigeonMath.mountPoseToRobotRotation(skewed);
    Rotation3d robotToPigeon = pigeonToRobot.unaryMinus();

    // True linear acceleration in robot frame (m/s^2) and tilted gravity vector in robot frame (g).
    Translation3d trueRobotAccelMps2 = new Translation3d(3.4, -1.9, 0.2);
    Translation3d gravityRobotGs = new Translation3d(0.18, -0.12, 0.976);

    Translation3d linearPigeonGs = trueRobotAccelMps2.div(kG).rotateBy(robotToPigeon);
    Translation3d gravityPigeonGs = gravityRobotGs.rotateBy(robotToPigeon);
    Translation3d rawAccelPigeonGs = linearPigeonGs.plus(gravityPigeonGs);

    Translation3d recovered =
        PigeonMath.toRobotLinearAccelerationMetersPerSecondSquared(
            rawAccelPigeonGs.getX(),
            rawAccelPigeonGs.getY(),
            rawAccelPigeonGs.getZ(),
            gravityPigeonGs.getX(),
            gravityPigeonGs.getY(),
            gravityPigeonGs.getZ(),
            skewed);

    assertEquals(trueRobotAccelMps2.getX(), recovered.getX(), 1e-9);
    assertEquals(trueRobotAccelMps2.getY(), recovered.getY(), 1e-9);
    assertEquals(trueRobotAccelMps2.getZ(), recovered.getZ(), 1e-9);

    PigeonMath.MountPoseTransform xform = PigeonMath.MountPoseTransform.fromMountPose(skewed);
    assertEquals(
        recovered.getX(),
        xform.toRobotX(
            rawAccelPigeonGs.getX(),
            rawAccelPigeonGs.getY(),
            rawAccelPigeonGs.getZ(),
            gravityPigeonGs.getX(),
            gravityPigeonGs.getY(),
            gravityPigeonGs.getZ()),
        1e-9);
    assertEquals(
        recovered.getY(),
        xform.toRobotY(
            rawAccelPigeonGs.getX(),
            rawAccelPigeonGs.getY(),
            rawAccelPigeonGs.getZ(),
            gravityPigeonGs.getX(),
            gravityPigeonGs.getY(),
            gravityPigeonGs.getZ()),
        1e-9);
    var planar =
        xform.toRobot2d(
            rawAccelPigeonGs.getX(),
            rawAccelPigeonGs.getY(),
            rawAccelPigeonGs.getZ(),
            gravityPigeonGs.getX(),
            gravityPigeonGs.getY(),
            gravityPigeonGs.getZ());
    assertEquals(recovered.getX(), planar.getX(), 1e-9);
    assertEquals(recovered.getY(), planar.getY(), 1e-9);
  }
}
