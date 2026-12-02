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
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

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
    ChassisVelocities turretDesired = new ChassisVelocities(2.4, -1.1, 4.5);

    ChassisVelocities center = SwerveChassis.toChassisCenterSpeeds(turretDesired, cornerTurret);
    ChassisVelocities recovered = SwerveChassis.toPointSpeeds(center, cornerTurret);

    assertEquals(turretDesired.vx, recovered.vx, 1e-9);
    assertEquals(turretDesired.vy, recovered.vy, 1e-9);
    assertEquals(turretDesired.omega, recovered.omega, 1e-9);
  }

  @Test
  void lockedPivotAroundFrontLeftModuleKeepsPivotWheelPlantedUnderLimits() {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    Translation2d fl = p.moduleLocations()[0];

    // Pure CCW dodge spin around Front-Left module at aggressive rate (triggers speed, traction,
    // centrifugal, and battery limits), followed by hard braking back to zero.
    ChassisVelocities spinAtFL = new ChassisVelocities(0.0, 0.0, 8.0);
    ChassisVelocities desiredSpin = SwerveChassis.toChassisCenterSpeeds(spinAtFL, fl);

    Rotation2d[] initAngles = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(initAngles, p.massKg());

    for (int step = 0; step < 55; step++) {
      ChassisVelocities target = step < 30 ? desiredSpin : new ChassisVelocities();
      sp = gen.generate(sp, target, 0.02, 11.5, 1.0, 80.0, null, fl);

      // Velocity of the FL pivot point and FL wheel must stay mathematically planted (~0 m/s)
      // through spin-up, cruise, traction/battery limiting, and braking.
      ChassisVelocities velAtFL = SwerveChassis.toPointSpeeds(sp.chassisSpeeds, fl);
      double flPivotDrift = Math.hypot(velAtFL.vx, velAtFL.vy);
      assertTrue(
          flPivotDrift < 1e-6,
          "Step " + step + ": expected FL pivot planted, got drift=" + flPivotDrift + " m/s");
      assertTrue(
          Math.abs(sp.moduleStates[0].velocity) < 1e-6,
          "Step " + step + ": FL wheel speed=" + sp.moduleStates[0].velocity);

      if (step == 29) {
        assertTrue(
            sp.chassisSpeeds.omega > 4.0,
            "Expected vigorous corner spin rate: " + sp.chassisSpeeds.omega);
        assertTrue(
            Math.abs(sp.moduleStates[3].velocity) <= p.maxModuleSpeedMetersPerSec() + 0.05,
            "Opposite BR wheel must stay within max module speed");
      }
    }
    assertEquals(0.0, sp.chassisSpeeds.omega, 0.05);
  }

  @Test
  void cornerTurretShootWhileMovingHasZeroTurretSkewOverTimestep() {
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    Translation2d turret = new Translation2d(-0.22, 0.20);
    double dt = 0.02;

    ChassisVelocities turretCmd = new ChassisVelocities(2.0, -0.5, 3.0);
    ChassisVelocities centerCmd = SwerveChassis.toChassisCenterSpeeds(turretCmd, turret);
    SwerveSetpoint prev =
        new SwerveSetpoint(
            centerCmd,
            kin.toSwerveModuleVelocities(centerCmd),
            new double[4],
            new double[4],
            new double[] {166.7, 166.7, 166.7, 166.7},
            0.0);

    SwerveSetpoint next = gen.generate(prev, centerCmd, dt, 12.0, 1.1, 100.0, null, turret);

    // Integrate the commanded wheel twist via exact SE(2) exponential map and check turret motion.
    ChassisVelocities wheelBody = kin.toChassisVelocities(next.moduleStates);
    Pose2d endPose =
        integrateTwist(Pose2d.ZERO, wheelBody.vx * dt, wheelBody.vy * dt, wheelBody.omega * dt);
    Translation2d turretEnd = endPose.getTranslation().plus(turret.rotateBy(endPose.getRotation()));
    Translation2d turretDelta = turretEnd.minus(turret);

    assertEquals(turretCmd.vx * dt, turretDelta.getX(), 1e-6);
    assertEquals(turretCmd.vy * dt, turretDelta.getY(), 1e-6);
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

    Rotation2d[] initAngles = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(initAngles, p.massKg());
    ChassisVelocities desiredSpin =
        SwerveChassis.toChassisCenterSpeeds(new ChassisVelocities(0.0, 0.0, 6.0), fl);

    double prevVx = 0.0;
    double prevVy = 0.0;
    double initialMu = grip.getEstimatedMu();

    for (int step = 1; step <= 60; step++) {
      ChassisVelocities cmd = step <= 35 ? desiredSpin : new ChassisVelocities();
      sp = gen.generate(sp, cmd, dt, 12.0, 1.1, 100.0, null, fl);

      // Exact rigid-body evolution over dt for the setpoint wheel velocities.
      ChassisVelocities body = kin.toChassisVelocities(sp.moduleStates);
      truePose = integrateTwist(truePose, body.vx * dt, body.vy * dt, body.omega * dt);
      for (int i = 0; i < 4; i++) {
        positions[i] =
            new SwerveModulePosition(
                positions[i].distance + sp.moduleStates[i].velocity * dt, sp.moduleStates[i].angle);
      }

      // True robot-frame inertial acceleration at chassis origin: dv/dt + omega x v.
      double imuAx = (body.vx - prevVx) / dt - body.omega * body.vy;
      double imuAy = (body.vy - prevVy) / dt + body.omega * body.vx;
      prevVx = body.vx;
      prevVy = body.vy;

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
          body.omega,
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
    SwerveModuleVelocity[] slippedStates = steadySpin.moduleStates.clone();
    slippedStates[3] =
        new SwerveModuleVelocity(
            slippedStates[3].velocity + Math.copySign(1.5, slippedStates[3].velocity),
            slippedStates[3].angle);
    double[] slipCurrents = {10.0, 30.0, 30.0, 90.0};
    grip.update(
        slippedStates,
        slipCurrents,
        steadySpin.wheelNormalLoadsN,
        steadySpin.chassisSpeeds.omega,
        8.0,
        dt);
    assertTrue(grip.isAnyWheelSlipping(), "Real BR wheelspin during corner spin must be detected");
  }

  @Test
  void selectPivotModuleChoosesLeadingInsideCornerForAllManeuvers() {
    Translation2d[] locs = profile().moduleLocations();
    Translation2d fl = locs[0];
    Translation2d fr = locs[1];
    Translation2d bl = locs[2];
    Translation2d br = locs[3];

    // Forward + CCW spin -> Front-Left
    assertEquals(fl, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(2.0, 0.0, 3.0)));
    // Forward + CW spin -> Front-Right
    assertEquals(fr, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(2.0, 0.0, -3.0)));
    // Reverse + CCW spin -> Back-Right (inside of left turn while reversing)
    assertEquals(br, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(-2.0, 0.0, 3.0)));
    // Reverse + CW spin -> Back-Left
    assertEquals(bl, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(-2.0, 0.0, -3.0)));
    // Stationary + CCW spin -> Front-Left
    assertEquals(fl, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(0.0, 0.0, 3.0)));
    // Stationary + CW spin -> Front-Right
    assertEquals(fr, SwerveChassis.selectPivotModule(locs, new ChassisVelocities(0.0, 0.0, -3.0)));
  }
}
