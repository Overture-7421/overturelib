// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.ChassisForces;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

class ChassisForceMathTest {

  @Test
  void projectsChassisWrenchAndPerWheelForcesAndAvoidsDoubleCounting() {
    Translation2d[] locs = {
      new Translation2d(0.3, 0.3),
      new Translation2d(0.3, -0.3),
      new Translation2d(-0.3, 0.3),
      new Translation2d(-0.3, -0.3)
    };
    double[] equalLoads = {150.0, 150.0, 150.0, 150.0};
    SwerveModuleVelocity[] straight = {
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO)
    };

    assertNull(
        ChassisForceMath.resolveWheelLongitudinalNewtons(
            ChassisForces.ZERO, locs, equalLoads, straight));

    // Pure +X chassis force of 200 N splits equally to 50 N per wheel.
    double[] fwd =
        ChassisForceMath.resolveWheelLongitudinalNewtons(
            ChassisForces.fromRobotRelative(200.0, 0.0, 0.0), locs, equalLoads, straight);
    for (double f : fwd) {
      assertEquals(50.0, f, 1e-6);
    }

    // Per-wheel PathPlanner/Choreo forces project onto wheel rolling axis.
    SwerveModuleVelocity[] angled = {
      new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(90.0)),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(180.0)),
      new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(-90.0))
    };
    double[] perWheel =
        ChassisForceMath.resolveWheelLongitudinalNewtons(
            ChassisForces.fromPerWheelRobotRelative(
                new double[] {0.0, 40.0, 30.0, 0.0}, new double[] {60.0, 0.0, 0.0, -50.0}),
            locs,
            equalLoads,
            angled);
    assertEquals(60.0, perWheel[0], 1e-6);
    assertEquals(40.0, perWheel[1], 1e-6);
    assertEquals(-30.0, perWheel[2], 1e-6);
    assertEquals(50.0, perWheel[3], 1e-6);

    // Non-double-counting blend.
    assertEquals(80.0, ChassisForceMath.blendWheelForceNewtons(70.0, 80.0), 1e-9);
    assertEquals(-60.0, ChassisForceMath.blendWheelForceNewtons(-40.0, -60.0), 1e-9);
    assertEquals(30.0, ChassisForceMath.blendWheelForceNewtons(-20.0, 50.0), 1e-9);
  }

  @Test
  void externalForceFeedforwardInjectsGripClampedStatorAmpsInDrivetrainDynamics() {
    ChassisProfile profile = ChassisProfile.builder().build();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    Rotation2d[] init = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    DrivetrainDynamics dyn = new DrivetrainDynamics(profile, kin, 7.5, 55.0, 120.0, 0.0, 0.0, init);

    // At steady zero velocity, zero external force gives 0 A; 200 N forward force gives positive
    // amps.
    StepResult baseline =
        dyn.step(
            new ChassisVelocities(),
            new ChassisVelocities(),
            Translation2d.ZERO,
            false,
            12.2,
            0.02,
            1.0,
            ChassisForces.ZERO);
    assertEquals(0.0, baseline.moduleCommands()[0].feedforwardStatorAmps(), 1e-9);

    StepResult pushed =
        dyn.step(
            new ChassisVelocities(),
            new ChassisVelocities(),
            Translation2d.ZERO,
            false,
            12.2,
            0.02,
            1.02,
            ChassisForces.fromRobotRelative(200.0, 0.0, 0.0));
    double expectedAmps = 50.0 * profile.statorAmpsPerNewton();
    assertEquals(expectedAmps, pushed.moduleCommands()[0].feedforwardStatorAmps(), 1e-3);

    // Absurdly huge 50,000 N request must still be clamped by tire traction / stator ceiling.
    StepResult clamped =
        dyn.step(
            new ChassisVelocities(),
            new ChassisVelocities(),
            Translation2d.ZERO,
            false,
            12.2,
            0.02,
            1.04,
            ChassisForces.fromRobotRelative(50000.0, 0.0, 0.0));
    assertTrue(
        clamped.moduleCommands()[0].feedforwardStatorAmps() <= profile.statorCurrentLimitAmps());
  }
}
