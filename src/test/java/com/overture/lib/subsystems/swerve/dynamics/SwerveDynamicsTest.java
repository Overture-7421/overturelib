// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

class SwerveDynamicsTest {
  private static ChassisProfile shelbyProfile() {
    double tx = UnitConversions.inchesToMeters(11.125);
    double ty = UnitConversions.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.03886)
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(UnitConversions.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .statorCurrentLimitAmps(80.0)
        .supplyCurrentLimitAmps(60.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .build();
  }

  private static SwerveDriveKinematics kinematicsOf(ChassisProfile p) {
    return new SwerveDriveKinematics(p.moduleLocations());
  }

  @Test
  void derivedConstantsMatchKrakenX60FocDrivetrain() {
    ChassisProfile p = shelbyProfile();
    assertEquals(4.39, p.maxModuleSpeedMetersPerSec(), 0.05);
    assertEquals(0.873, p.derivedKVVoltsPerWheelRps(), 0.01);
    assertTrue(p.newtonsPerStatorAmp() > 2.0 && p.newtonsPerStatorAmp() < 3.5);
  }

  @Test
  void weightTransferConservesWeightAndMoments() {
    ChassisProfile p = shelbyProfile();
    Translation3d com = new Translation3d(0.05, -0.03, 0.25);
    double ax = 6.0;
    double ay = -4.0;
    double[] loads = WeightTransferModel.computeNormalLoads(p, com, ax, ay);

    double mg = p.massKg() * ChassisProfile.kGravityMps2;
    double sumN = 0.0;
    double sumMx = 0.0;
    double sumMy = 0.0;
    Translation2d[] locs = p.moduleLocations();
    for (int i = 0; i < 4; i++) {
      assertTrue(loads[i] > 0.0);
      sumN += loads[i];
      sumMx += loads[i] * (locs[i].getX() - com.getX());
      sumMy += loads[i] * (locs[i].getY() - com.getY());
    }
    assertEquals(mg, sumN, 1e-6);
    assertEquals(-p.massKg() * ax * com.getZ(), sumMx, 1e-6);
    assertEquals(-p.massKg() * ay * com.getZ(), sumMy, 1e-6);
    // Accelerating +X shifts weight rearward: back wheels carry more load than front wheels.
    assertTrue(loads[2] + loads[3] > loads[0] + loads[1]);
  }

  @Test
  void setpointGeneratorRespectsFrictionAndConvergesToTarget() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    ChassisVelocities target = new ChassisVelocities(4.0, 0.0, 0.0);
    double mu = 0.8;
    for (int step = 0; step < 60; step++) {
      SwerveSetpoint next = gen.generate(sp, target, 0.02, 12.2, mu, 160.0, null);
      double accel = (next.chassisSpeeds.vx - sp.chassisSpeeds.vx) / 0.02;
      // Physical upper bound: cannot exceed mu * g
      assertTrue(accel <= mu * ChassisProfile.kGravityMps2 + 0.15, "Accel exceeded mu*g: " + accel);
      sp = next;
    }
    assertEquals(4.0, sp.chassisSpeeds.vx, 0.15);
  }

  @Test
  void batteryBudgetLimitsAccelerationButNeverThrottlesBraking() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());
    // Bring robot up to 2.0 m/s
    for (int i = 0; i < 30; i++) {
      sp = gen.generate(sp, new ChassisVelocities(2.0, 0.0, 0.0), 0.02, 12.0, 1.1, 200.0, null);
    }

    // Accelerating with a tight 35 A budget must produce less acceleration than with a 200 A
    // budget.
    SwerveSetpoint tightAccel =
        gen.generate(sp, new ChassisVelocities(4.2, 0.0, 0.0), 0.02, 11.5, 1.1, 35.0, null);
    SwerveSetpoint wideAccel =
        gen.generate(sp, new ChassisVelocities(4.2, 0.0, 0.0), 0.02, 11.5, 1.1, 200.0, null);
    assertTrue(tightAccel.chassisSpeeds.vx < wideAccel.chassisSpeeds.vx);

    // Braking (2.0 -> 0.0) should NOT be slowed down by a tight 35 A battery budget.
    SwerveSetpoint tightBrake =
        gen.generate(sp, new ChassisVelocities(0.0, 0.0, 0.0), 0.02, 11.5, 1.1, 35.0, null);
    SwerveSetpoint wideBrake =
        gen.generate(sp, new ChassisVelocities(0.0, 0.0, 0.0), 0.02, 11.5, 1.1, 200.0, null);
    assertEquals(wideBrake.chassisSpeeds.vx, tightBrake.chassisSpeeds.vx, 1e-6);
  }

  @Test
  void reversalConvergesSmoothlyAndStepIsFast() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());
    for (int i = 0; i < 40; i++) {
      sp = gen.generate(sp, new ChassisVelocities(3.5, 0.0, 0.0), 0.02, 12.0, 1.0, 140.0, null);
    }
    assertTrue(sp.chassisSpeeds.vx > 3.0);

    long t0 = System.nanoTime();
    for (int i = 0; i < 100; i++) {
      sp = gen.generate(sp, new ChassisVelocities(-3.5, 0.0, 0.0), 0.02, 12.0, 1.0, 140.0, null);
      // 180-degree reversal must invert drive velocity rather than spinning azimuths 180 degrees.
      for (int m = 0; m < 4; m++) {
        assertTrue(
            Math.abs(sp.moduleStates[m].angle.getDegrees()) < 5.0,
            "Module " + m + " spun azimuth to " + sp.moduleStates[m].angle.getDegrees() + " deg");
      }
    }
    double avgUs = (System.nanoTime() - t0) / 100_000.0;
    assertEquals(-3.5, sp.chassisSpeeds.vx, 0.15);
    assertTrue(sp.moduleStates[0].velocity < -3.0);
    assertTrue(avgUs < 200.0, "Setpoint step took too long: " + avgUs + " us");
  }

  @Test
  void turningWhileMovingIsResponsiveAndStopsCrisply() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    // Accelerate to full forward speed (~4.3 m/s) along +X field.
    double maxSpeed = p.maxModuleSpeedMetersPerSec();
    double dt = 0.02;
    for (int i = 0; i < 40; i++) {
      sp = gen.generate(sp, new ChassisVelocities(maxSpeed, 0.0, 0.0), dt, 12.0, 1.1, 110.0, null);
    }
    assertTrue(sp.chassisSpeeds.vx > 4.0);

    // Snap full right stick (1.5 rot/s = 9.42 rad/s) while keeping full forward field-relative
    // left stick (identical to DriveCommand): must ramp briskly (> 3.0 rad/s in 0.30 s) and reach
    // > 5.0 rad/s steady state without artificial floor throttling.
    double fullTurnCmd = 1.5 * 2.0 * Math.PI;
    double headingRad = 0.0;
    for (int i = 0; i < 15; i++) {
      ChassisVelocities desiredRobot =
          new ChassisVelocities(maxSpeed, 0.0, fullTurnCmd)
              .toRobotRelative(new Rotation2d(headingRad));
      sp = gen.generate(sp, desiredRobot, dt, 11.8, 1.1, 110.0, null);
      headingRad += sp.chassisSpeeds.omega * dt;
    }
    assertTrue(
        sp.chassisSpeeds.omega > 3.0,
        "Turn-in while moving at full speed was sluggish: omega=" + sp.chassisSpeeds.omega);

    for (int i = 0; i < 12; i++) {
      ChassisVelocities desiredRobot =
          new ChassisVelocities(maxSpeed, 0.0, fullTurnCmd)
              .toRobotRelative(new Rotation2d(headingRad));
      sp = gen.generate(sp, desiredRobot, dt, 11.8, 1.1, 110.0, null);
      headingRad += sp.chassisSpeeds.omega * dt;
    }
    assertTrue(
        sp.chassisSpeeds.omega > 5.0,
        "Steady turn rate while moving full speed too low: omega=" + sp.chassisSpeeds.omega);

    // Release right stick while continuing field-relative forward: spin must brake back below
    // 0.5 rad/s within 0.28 s (14 steps) so heading does not drift/overshoot.
    for (int i = 0; i < 14; i++) {
      ChassisVelocities desiredRobot =
          new ChassisVelocities(maxSpeed, 0.0, 0.0).toRobotRelative(new Rotation2d(headingRad));
      sp = gen.generate(sp, desiredRobot, dt, 11.8, 1.1, 110.0, null);
      headingRad += sp.chassisSpeeds.omega * dt;
    }
    assertEquals(
        Math.abs(sp.chassisSpeeds.omega) < 0.5,
        true,
        "Spin braking while moving was sluggish: omega=" + sp.chassisSpeeds.omega);
  }

  @Test
  void azimuthVelocityFeedforwardMatchesOppositeOfChassisSpinWhileTranslating() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    // Bring chassis into steady field-relative translation + CCW spin (+4.0 rad/s).
    double omega = 4.0;
    double heading = 0.0;
    Rotation2d[] anglesMinus1 = new Rotation2d[4];
    double[] midAzVel = new double[4];
    for (int i = 0; i < 35; i++) {
      heading += sp.chassisSpeeds.omega * 0.02;
      ChassisVelocities desired =
          new ChassisVelocities(2.4, 0.0, omega).toRobotRelative(new Rotation2d(heading));
      sp = gen.generate(sp, desired, 0.02, 12.0, 1.1, 140.0, null);
      if (i == 32) {
        for (int m = 0; m < 4; m++) {
          anglesMinus1[m] = sp.moduleStates[m].angle;
        }
      } else if (i == 33) {
        midAzVel = sp.azimuthVelocitiesRadPerSec.clone();
      }
    }

    // Centered finite-difference d(theta_m)/dt at step 33 must match analytical azimuth velocity
    // FF.
    for (int m = 0; m < 4; m++) {
      double centeredDiffRate = sp.moduleStates[m].angle.minus(anglesMinus1[m]).getRadians() / 0.04;
      assertEquals(centeredDiffRate, midAzVel[m], 0.35);
    }
    assertTrue(
        p.derivedTurnKVVoltsPerAzimuthRps() > 1.5 && p.derivedTurnKVVoltsPerAzimuthRps() < 3.5);
  }

  @Test
  void topSpeedCentripetalCorneringIsNotChokedByLongitudinalBackEmf() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    double maxSpeed = p.maxModuleSpeedMetersPerSec();
    // Accelerate to near voltage-limited free speed at 11.4 V (~4.17 m/s).
    for (int i = 0; i < 45; i++) {
      sp =
          gen.generate(sp, new ChassisVelocities(maxSpeed, 0.0, 0.0), 0.02, 11.4, 1.1, 120.0, null);
    }
    assertTrue(sp.chassisSpeeds.vx > 4.0);

    // Command a pure 90-degree centripetal turn (+vy = 1.0 m/s while cruising near +vx max).
    SwerveSetpoint next =
        gen.generate(
            sp, new ChassisVelocities(sp.chassisSpeeds.vx, 1.5, 0.0), 0.02, 11.4, 1.1, 120.0, null);
    double ay = (next.chassisSpeeds.vy - sp.chassisSpeeds.vy) / 0.02;
    assertTrue(ay > 6.0, "Expected crisp centripetal cornering accel at top speed, got ay=" + ay);
  }

  @Test
  void offAxisReversalFlipsWheelDriveDirectionInsteadOfSweepingAzimuth180Degrees() {
    ChassisProfile p = shelbyProfile();
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kinematicsOf(p));
    Rotation2d[] zeros = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    // Cruise forward with small lateral drift (+3.0, +0.35) m/s.
    for (int i = 0; i < 40; i++) {
      sp = gen.generate(sp, new ChassisVelocities(3.0, 0.35, 0.0), 0.01, 12.0, 1.1, 120.0, null);
    }
    Rotation2d[] initialAngles = new Rotation2d[4];
    for (int m = 0; m < 4; m++) {
      initialAngles[m] = sp.moduleStates[m].angle;
    }

    // Reverse stick with slightly different lateral offset (-3.0, +0.15) m/s so the 2D velocity
    // vector passes close to the origin on one side: azimuths must stay near their original line
    // and invert wheel velocity instead of sweeping 180 degrees around the detour arc.
    double maxSwingDeg = 0.0;
    for (int i = 0; i < 80; i++) {
      sp = gen.generate(sp, new ChassisVelocities(-3.0, 0.15, 0.0), 0.01, 12.0, 1.1, 120.0, null);
      for (int m = 0; m < 4; m++) {
        double deltaDeg = Math.abs(sp.moduleStates[m].angle.minus(initialAngles[m]).getDegrees());
        maxSwingDeg = Math.max(maxSwingDeg, deltaDeg);
      }
    }
    assertTrue(
        maxSwingDeg < 30.0,
        "Expected wheel drive reversal with <30 deg azimuth swing, got " + maxSwingDeg + " deg");
    assertTrue(
        sp.chassisSpeeds.vx < -2.5,
        "Expected crisp reversal to -2.5 m/s, got vx=" + sp.chassisSpeeds.vx);
  }
}
