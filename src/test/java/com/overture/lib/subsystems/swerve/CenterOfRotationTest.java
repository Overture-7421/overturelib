// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.GripEstimator;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpoint;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpointGenerator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.Test;

class CenterOfRotationTest {
  private static final double kTx = Units.inchesToMeters(11.125);
  private static final double kTy = Units.inchesToMeters(10.875);

  private static ChassisProfile profile() {
    return ChassisProfile.builder()
        .massKg(68.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .moduleLocations(
            new Translation2d(kTx, kTy),
            new Translation2d(kTx, -kTy),
            new Translation2d(-kTx, kTy),
            new Translation2d(-kTx, -kTy))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .statorCurrentLimitAmps(120.0)
        .supplyCurrentLimitAmps(60.0)
        .build();
  }

  @Test
  void centerAndPointVelocityTransformsAreExactInverses() {
    Translation2d cornerTurret = new Translation2d(-0.25, 0.22);
    ChassisSpeeds turretDesired = new ChassisSpeeds(2.4, -1.1, 4.5);

    ChassisSpeeds center = SwerveChassis.toChassisCenterSpeeds(turretDesired, cornerTurret);
    ChassisSpeeds recovered = SwerveChassis.toPointSpeeds(center, cornerTurret);

    assertEquals(turretDesired.vxMetersPerSecond, recovered.vxMetersPerSecond, 1e-9);
    assertEquals(turretDesired.vyMetersPerSecond, recovered.vyMetersPerSecond, 1e-9);
    assertEquals(turretDesired.omegaRadiansPerSecond, recovered.omegaRadiansPerSecond, 1e-9);
  }

  @Test
  void lockedPivotAroundFrontLeftModuleKeepsPivotWheelPlantedUnderLimits() {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    Translation2d fl = p.moduleLocations()[0];

    // Pure CCW dodge spin around Front-Left module at aggressive rate (triggers speed, traction,
    // centrifugal, and battery limits), followed by hard braking back to zero.
    ChassisSpeeds spinAtFL = new ChassisSpeeds(0.0, 0.0, 8.0);
    ChassisSpeeds desiredSpin = SwerveChassis.toChassisCenterSpeeds(spinAtFL, fl);

    Rotation2d[] initAngles = {
      Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero
    };
    SwerveSetpoint sp = SwerveSetpoint.stationary(initAngles, p.massKg());

    for (int step = 0; step < 55; step++) {
      ChassisSpeeds target = step < 30 ? desiredSpin : new ChassisSpeeds();
      sp = gen.generate(sp, target, 0.02, 11.5, 1.0, 80.0, null, fl);

      // Velocity of the FL pivot point and FL wheel must stay mathematically planted (~0 m/s)
      // through spin-up, cruise, traction/battery limiting, and braking.
      ChassisSpeeds velAtFL = SwerveChassis.toPointSpeeds(sp.chassisSpeeds, fl);
      double flPivotDrift = Math.hypot(velAtFL.vxMetersPerSecond, velAtFL.vyMetersPerSecond);
      assertTrue(
          flPivotDrift < 1e-6,
          "Step " + step + ": expected FL pivot planted, got drift=" + flPivotDrift + " m/s");
      assertTrue(
          Math.abs(sp.moduleStates[0].speedMetersPerSecond) < 1e-6,
          "Step " + step + ": FL wheel speed=" + sp.moduleStates[0].speedMetersPerSecond);

      if (step == 29) {
        assertTrue(
            sp.chassisSpeeds.omegaRadiansPerSecond > 4.0,
            "Expected vigorous corner spin rate: " + sp.chassisSpeeds.omegaRadiansPerSecond);
        assertTrue(
            Math.abs(sp.moduleStates[3].speedMetersPerSecond)
                <= p.maxModuleSpeedMetersPerSec() + 0.05,
            "Opposite BR wheel must stay within max module speed");
      }
    }
    assertEquals(0.0, sp.chassisSpeeds.omegaRadiansPerSecond, 0.05);
  }

  @Test
  void cornerTurretShootWhileMovingHasZeroTurretSkewOverTimestep() {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    Translation2d turret = new Translation2d(-0.22, 0.20);
    double dt = 0.02;

    ChassisSpeeds turretCmd = new ChassisSpeeds(2.0, -0.5, 3.0);
    ChassisSpeeds centerCmd = SwerveChassis.toChassisCenterSpeeds(turretCmd, turret);
    SwerveSetpoint prev =
        new SwerveSetpoint(
            centerCmd,
            kin.toSwerveModuleStates(centerCmd),
            new double[4],
            new double[4],
            new double[] {166.7, 166.7, 166.7, 166.7},
            0.0);

    SwerveSetpoint next = gen.generate(prev, centerCmd, dt, 12.0, 1.1, 100.0, null, turret);

    // Integrate the commanded wheel twist via exact SE(2) exponential map and check turret motion.
    ChassisSpeeds wheelBody = kin.toChassisSpeeds(next.moduleStates);
    Pose2d endPose =
        integrateTwist(
            Pose2d.kZero,
            wheelBody.vxMetersPerSecond * dt,
            wheelBody.vyMetersPerSecond * dt,
            wheelBody.omegaRadiansPerSecond * dt);
    Translation2d turretEnd = endPose.getTranslation().plus(turret.rotateBy(endPose.getRotation()));
    Translation2d turretDelta = turretEnd.minus(turret);

    assertEquals(turretCmd.vxMetersPerSecond * dt, turretDelta.getX(), 1e-6);
    assertEquals(turretCmd.vyMetersPerSecond * dt, turretDelta.getY(), 1e-6);
  }

  private static Pose2d integrateTwist(Pose2d pose, double dx, double dy, double dtheta) {
    double s = Math.abs(dtheta) < 1e-9 ? 1.0 - (dtheta * dtheta) / 6.0 : Math.sin(dtheta) / dtheta;
    double c = Math.abs(dtheta) < 1e-9 ? 0.5 * dtheta : (1.0 - Math.cos(dtheta)) / dtheta;
    Translation2d localDelta = new Translation2d(dx * s - dy * c, dx * c + dy * s);
    return new Pose2d(
        pose.getTranslation().plus(localDelta.rotateBy(pose.getRotation())),
        pose.getRotation().plus(new Rotation2d(dtheta)));
  }

  @Test
  void slipAwarePoseEstimatorAndGripEstimatorAreUnaffectedByCleanCornerSpin() {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    GripEstimator grip = new GripEstimator(p);
    Translation2d fl = p.moduleLocations()[0];
    double dt = 0.02;

    SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    Pose2d truePose = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(30.0));
    Translation2d initialFlWorld =
        truePose.getTranslation().plus(fl.rotateBy(truePose.getRotation()));

    SlipAwarePoseEstimator estimator =
        new SlipAwarePoseEstimator(kin, truePose.getRotation(), positions, truePose);

    Rotation2d[] initAngles = {
      Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero
    };
    SwerveSetpoint sp = SwerveSetpoint.stationary(initAngles, p.massKg());
    ChassisSpeeds desiredSpin =
        SwerveChassis.toChassisCenterSpeeds(new ChassisSpeeds(0.0, 0.0, 6.0), fl);

    double prevVx = 0.0;
    double prevVy = 0.0;
    double initialMu = grip.getEstimatedMu();

    for (int step = 1; step <= 60; step++) {
      ChassisSpeeds cmd = step <= 35 ? desiredSpin : new ChassisSpeeds();
      sp = gen.generate(sp, cmd, dt, 12.0, 1.1, 100.0, null, fl);

      // Exact rigid-body evolution over dt for the setpoint wheel velocities.
      ChassisSpeeds body = kin.toChassisSpeeds(sp.moduleStates);
      truePose =
          integrateTwist(
              truePose,
              body.vxMetersPerSecond * dt,
              body.vyMetersPerSecond * dt,
              body.omegaRadiansPerSecond * dt);
      for (int i = 0; i < 4; i++) {
        positions[i] =
            new SwerveModulePosition(
                positions[i].distanceMeters + sp.moduleStates[i].speedMetersPerSecond * dt,
                sp.moduleStates[i].angle);
      }

      // True robot-frame inertial acceleration at chassis origin: dv/dt + omega x v.
      double imuAx =
          (body.vxMetersPerSecond - prevVx) / dt
              - body.omegaRadiansPerSecond * body.vyMetersPerSecond;
      double imuAy =
          (body.vyMetersPerSecond - prevVy) / dt
              + body.omegaRadiansPerSecond * body.vxMetersPerSecond;
      prevVx = body.vxMetersPerSecond;
      prevVy = body.vyMetersPerSecond;

      Pose2d estPose =
          estimator.updateWithTime(step * dt, truePose.getRotation(), positions, imuAx, imuAy);

      // Simulate realistic motor currents from setpoint feedforward forces.
      double[] currents = new double[4];
      for (int i = 0; i < 4; i++) {
        currents[i] = sp.wheelFeedforwardNewtons[i] * p.statorAmpsPerNewton();
      }
      grip.update(
          sp.moduleStates,
          currents,
          sp.wheelNormalLoadsN,
          body.omegaRadiansPerSecond,
          Math.hypot(imuAx, imuAy),
          dt);

      assertFalse(
          estimator.isSlipping(),
          "Step "
              + step
              + ": false slip in SlipAwarePoseEstimator, mag="
              + estimator.getSlipMagnitudeMetersPerSecondSquared());
      assertFalse(grip.isAnyWheelSlipping(), "Step " + step + ": false slip in GripEstimator");
      assertTrue(
          estPose.getTranslation().getDistance(truePose.getTranslation()) < 0.005,
          "Step " + step + ": pose drift during corner spin");

      // The world position of the FL pivot point stays planted within 5 mm throughout.
      Translation2d flWorld = estPose.getTranslation().plus(fl.rotateBy(estPose.getRotation()));
      assertTrue(
          flWorld.getDistance(initialFlWorld) < 0.005,
          "Step " + step + ": FL world point drifted by " + flWorld.getDistance(initialFlWorld));
    }

    assertTrue(
        grip.getEstimatedMu() >= initialMu - 0.02,
        "Clean corner spin must not collapse estimated mu: " + grip.getEstimatedMu());

    // Now inject real slip on BR (+1.5 m/s excess wheelspin) during a steady corner spin and verify
    // GripEstimator still detects it immediately.
    SwerveSetpoint steadySpin = SwerveSetpoint.stationary(initAngles, p.massKg());
    for (int k = 0; k < 25; k++) {
      steadySpin = gen.generate(steadySpin, desiredSpin, dt, 12.0, 1.1, 100.0, null, fl);
    }
    SwerveModuleState[] slippedStates = steadySpin.moduleStates.clone();
    slippedStates[3] =
        new SwerveModuleState(
            slippedStates[3].speedMetersPerSecond
                + Math.copySign(1.5, slippedStates[3].speedMetersPerSecond),
            slippedStates[3].angle);
    double[] slipCurrents = {10.0, 30.0, 30.0, 90.0};
    grip.update(
        slippedStates,
        slipCurrents,
        steadySpin.wheelNormalLoadsN,
        steadySpin.chassisSpeeds.omegaRadiansPerSecond,
        8.0,
        dt);
    assertTrue(grip.isAnyWheelSlipping(), "Real BR wheelspin during corner spin must be detected");
  }
}
