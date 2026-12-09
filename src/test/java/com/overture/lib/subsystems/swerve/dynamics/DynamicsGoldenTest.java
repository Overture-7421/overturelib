// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static com.overture.lib.testing.GoldenAssertions.assertMatchesGolden;
import static com.overture.lib.testing.GoldenAssertions.fmt;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Golden characterization tests for {@link DrivetrainDynamics}, {@link SwerveSetpointGenerator},
 * {@link GripEstimator}, and {@link BatteryBudget}.
 */
class DynamicsGoldenTest {
  private static final double kTol = 1e-12;

  private static ChassisProfile shelbyProfile(double comZ) {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.03886)
        .centerOfMass(new Translation3d(0.02, -0.01, comZ))
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .turnGearRatio(287.0 / 11.0)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .turnMotor(DCMotor.getKrakenX44Foc(1))
        .statorCurrentLimitAmps(120.0)
        .supplyCurrentLimitAmps(60.0)
        .build();
  }

  @Test
  void drivetrainDynamicsMatchesGoldenSequence() {
    ChassisProfile profile = shelbyProfile(0.22);
    SwerveDriveKinematics kin = new SwerveDriveKinematics(profile.moduleLocations());
    Rotation2d[] initAngles = {
      Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero
    };
    DrivetrainDynamics dyn =
        new DrivetrainDynamics(profile, kin, 9.4, 55.0, 115.0, 1.5, 0.35, initAngles);

    List<String> rows = new ArrayList<>();
    rows.add(
        "step,vx,vy,omega,mu,batt_r,budget_a,colliding,est_supply_a,"
            + "m0_v,m0_a,m0_az,m0_fa,m0_fv,m0_acc,"
            + "m3_v,m3_a,m3_az,m3_fa,m3_fv,m3_acc");

    double dt = 0.02;
    ChassisSpeeds measured = new ChassisSpeeds();
    ChassisSpeeds prevMeasured = new ChassisSpeeds();
    double t = 1.0;

    for (int i = 0; i < 120; i++) {
      t += dt;
      ChassisSpeeds desired;
      Translation2d cor = Translation2d.kZero;
      boolean xMode = false;
      double battV = 12.2;
      Translation2d imuAccel = new Translation2d(0.0, 0.0);
      double[] statorA = {35.0, 35.0, 35.0, 35.0};
      double[] supplyA = {14.0, 14.0, 14.0, 14.0};

      if (i < 25) {
        // Hard launch acceleration.
        desired = new ChassisSpeeds(4.2, 0.8, 0.5);
        battV = 11.6 - 0.03 * i;
        imuAccel = new Translation2d(4.5, 0.9);
        statorA = new double[] {95.0, 95.0, 90.0, 90.0};
        supplyA = new double[] {26.0, 26.0, 25.0, 25.0};
      } else if (i < 45) {
        // High-speed cruise + spin.
        desired = new ChassisSpeeds(3.0, -1.8, 3.2);
        battV = 11.2;
        imuAccel = new Translation2d(1.2, -2.5);
        statorA = new double[] {60.0, 55.0, 62.0, 58.0};
        supplyA = new double[] {18.0, 17.0, 19.0, 18.0};
      } else if (i < 65) {
        // Hard brake + reversal.
        desired = new ChassisSpeeds(-3.5, 1.0, -2.0);
        battV = 12.1;
        imuAccel = new Translation2d(-6.2, 1.8);
        statorA = new double[] {-85.0, -85.0, -80.0, -80.0};
        supplyA = new double[] {2.0, 2.0, 2.0, 2.0};
      } else if (i < 80) {
        // Collision spike at i == 65.
        desired = new ChassisSpeeds(2.0, 0.0, 0.0);
        imuAccel = i == 65 ? new Translation2d(-32.0, 14.0) : new Translation2d(0.5, 0.0);
        measured = i == 65 ? new ChassisSpeeds(0.1, 0.2, 0.0) : measured;
      } else if (i < 105) {
        // Sustained wall stall.
        desired = new ChassisSpeeds(4.0, 0.0, 0.0);
        measured = new ChassisSpeeds(0.05, 0.0, 0.0);
        battV = 10.2;
        statorA = new double[] {115.0, 115.0, 115.0, 115.0};
        supplyA = new double[] {28.0, 28.0, 28.0, 28.0};
      } else if (i < 115) {
        // Locked off-center pivot.
        desired = new ChassisSpeeds(0.5, 0.2, 3.5);
        cor = new Translation2d(0.32, 0.25);
        battV = 11.8;
      } else {
        // X-mode lock.
        desired = new ChassisSpeeds();
        xMode = true;
      }

      SwerveModuleState[] measMods = kin.toSwerveModuleStates(measured);
      ChassisAccels measAcc = new ChassisAccels(measured, prevMeasured, dt);
      prevMeasured = measured;

      dyn.observeSensors(
          measMods,
          measured,
          measAcc,
          statorA,
          supplyA,
          battV,
          measured.omegaRadiansPerSecond,
          imuAccel,
          dt,
          t);
      StepResult res = dyn.step(desired, measured, cor, xMode, battV, dt, t);

      ModuleCommand m0 = res.moduleCommands()[0];
      ModuleCommand m3 = res.moduleCommands()[3];
      rows.add(
          String.join(
              ",",
              String.valueOf(i),
              fmt(res.setpointSpeeds().vxMetersPerSecond),
              fmt(res.setpointSpeeds().vyMetersPerSecond),
              fmt(res.setpointSpeeds().omegaRadiansPerSecond),
              fmt(res.estimatedMu()),
              fmt(res.estimatedBatteryResistanceOhm()),
              fmt(res.currentBudgetA()),
              String.valueOf(res.colliding()),
              fmt(res.estimatedSupplyCurrentA()),
              fmt(m0.targetState().speedMetersPerSecond),
              fmt(m0.targetState().angle.getRadians()),
              fmt(m0.azimuthVelocityRadPerSec()),
              fmt(m0.feedforwardStatorAmps()),
              fmt(m0.feedforwardVolts()),
              fmt(m0.wheelAccelMps2()),
              fmt(m3.targetState().speedMetersPerSecond),
              fmt(m3.targetState().angle.getRadians()),
              fmt(m3.azimuthVelocityRadPerSec()),
              fmt(m3.feedforwardStatorAmps()),
              fmt(m3.feedforwardVolts()),
              fmt(m3.wheelAccelMps2())));

      // Advance measured velocity with a simple lag unless stalled/X-mode.
      if (i < 80 || i >= 105) {
        ChassisSpeeds sp = res.setpointSpeeds();
        measured =
            new ChassisSpeeds(
                measured.vxMetersPerSecond
                    + 0.55 * (sp.vxMetersPerSecond - measured.vxMetersPerSecond),
                measured.vyMetersPerSecond
                    + 0.55 * (sp.vyMetersPerSecond - measured.vyMetersPerSecond),
                measured.omegaRadiansPerSecond
                    + 0.55 * (sp.omegaRadiansPerSecond - measured.omegaRadiansPerSecond));
      }
    }

    assertMatchesGolden("drivetrain_dynamics_golden.csv", rows, kTol);
  }

  @Test
  void setpointGeneratorMatchesGoldenSweep() {
    List<String> rows = new ArrayList<>();
    rows.add(
        "case,vx,vy,omega,supply_a,n0,n1,n2,n3,"
            + "w0_v,w0_a,w0_f,w0_acc,w1_v,w1_a,w1_f,w1_acc,"
            + "w2_v,w2_a,w2_f,w2_acc,w3_v,w3_a,w3_f,w3_acc");

    record Case(
        String name,
        double comZ,
        ChassisSpeeds prev,
        ChassisSpeeds des,
        double battV,
        double mu,
        double budgetA,
        double[] gripScale,
        Translation2d cor) {}

    List<Case> cases =
        List.of(
            new Case(
                "launch_nominal",
                0.20,
                new ChassisSpeeds(0, 0, 0),
                new ChassisSpeeds(4.8, 0, 0),
                12.2,
                1.10,
                115.0,
                null,
                Translation2d.kZero),
            new Case(
                "launch_low_mu",
                0.20,
                new ChassisSpeeds(0, 0, 0),
                new ChassisSpeeds(4.8, 1.5, 0),
                12.2,
                0.62,
                115.0,
                null,
                Translation2d.kZero),
            new Case(
                "launch_high_com_tip",
                0.48,
                new ChassisSpeeds(0, 0, 0),
                new ChassisSpeeds(4.8, 0, 0),
                12.4,
                1.30,
                160.0,
                null,
                Translation2d.kZero),
            new Case(
                "launch_low_battery",
                0.20,
                new ChassisSpeeds(1.5, 0, 0),
                new ChassisSpeeds(4.8, 0, 0),
                9.2,
                1.10,
                60.0,
                null,
                Translation2d.kZero),
            new Case(
                "spin_plus_strafe",
                0.22,
                new ChassisSpeeds(2.5, -1.2, 1.5),
                new ChassisSpeeds(3.5, 2.5, 6.0),
                11.8,
                1.05,
                100.0,
                new double[] {0.82, 1.0, 0.88, 0.95},
                Translation2d.kZero),
            new Case(
                "hard_brake",
                0.25,
                new ChassisSpeeds(4.0, -1.0, 2.0),
                new ChassisSpeeds(-2.0, 0.5, -3.0),
                11.5,
                1.00,
                55.0,
                null,
                Translation2d.kZero),
            new Case(
                "locked_pivot_corner",
                0.20,
                new ChassisSpeeds(0.5, 0.8, 1.2),
                new ChassisSpeeds(1.2, 1.8, 4.5),
                12.0,
                1.10,
                115.0,
                null,
                new Translation2d(0.35, 0.30)),
            new Case(
                "locked_pivot_low_budget",
                0.20,
                new ChassisSpeeds(0.2, 0.4, 2.5),
                new ChassisSpeeds(0.8, 1.2, 5.5),
                10.0,
                0.75,
                65.0,
                new double[] {0.9, 0.85, 1.0, 0.9},
                new Translation2d(-0.28, 0.28)));

    for (Case c : cases) {
      ChassisProfile p = shelbyProfile(c.comZ);
      SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
      SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
      SwerveModuleState[] prevMods = kin.toSwerveModuleStates(c.prev);
      double[] initLoads = new double[4];
      for (int i = 0; i < 4; i++) {
        initLoads[i] = p.massKg() * ChassisProfile.kGravityMps2 / 4.0;
      }
      SwerveSetpoint prevSp =
          new SwerveSetpoint(c.prev, prevMods, new double[4], new double[4], initLoads, 0.0);

      // Run 5 ticks to let internal state / normal loads evolve.
      SwerveSetpoint cur = prevSp;
      for (int tick = 0; tick < 5; tick++) {
        cur = gen.generate(cur, c.des, 0.02, c.battV, c.mu, c.budgetA, c.gripScale, c.cor);
      }

      List<String> cells = new ArrayList<>();
      cells.add(c.name);
      cells.add(fmt(cur.chassisSpeeds.vxMetersPerSecond));
      cells.add(fmt(cur.chassisSpeeds.vyMetersPerSecond));
      cells.add(fmt(cur.chassisSpeeds.omegaRadiansPerSecond));
      cells.add(fmt(cur.estimatedDrivetrainSupplyCurrentA));
      for (int i = 0; i < 4; i++) {
        cells.add(fmt(cur.wheelNormalLoadsN[i]));
      }
      for (int i = 0; i < 4; i++) {
        cells.add(fmt(cur.moduleStates[i].speedMetersPerSecond));
        cells.add(fmt(cur.moduleStates[i].angle.getRadians()));
        cells.add(fmt(cur.wheelFeedforwardNewtons[i]));
        cells.add(fmt(cur.wheelFeedforwardAccelMps2[i]));
      }
      rows.add(String.join(",", cells));
    }

    assertMatchesGolden("setpoint_generator_golden.csv", rows, kTol);
  }

  @Test
  void gripAndBatteryEstimatorsMatchGolden() {
    ChassisProfile p = shelbyProfile(0.20);
    GripEstimator grip = new GripEstimator(p);
    BatteryBudget batt = new BatteryBudget(9.4, 55.0, 115.0);
    double[] loads = {170.0, 165.0, 168.0, 164.0};

    List<String> rows = new ArrayList<>();
    rows.add("phase,step,mu,tcs0,tcs1,tcs2,tcs3,batt_budget,batt_r,batt_voc");

    double dt = 0.02;
    for (int i = 0; i < 80; i++) {
      SwerveModuleState[] mods;
      double[] stator;
      double imuMag;
      double omega = 0.0;
      double battV;
      double supplyI;

      if (i < 20) {
        // Clean hard accel with IMU.
        double v = 0.5 + 0.14 * i;
        mods = uniform(v);
        stator = new double[] {85, 85, 85, 85};
        imuMag = 7.0;
        battV = 12.4 - 0.022 * (20 + i * 3);
        supplyI = 20 + i * 3;
      } else if (i < 40) {
        // Wheel 0 slipping significantly faster than median.
        mods =
            new SwerveModuleState[] {
              new SwerveModuleState(3.6, Rotation2d.kZero),
              new SwerveModuleState(2.2, Rotation2d.kZero),
              new SwerveModuleState(2.25, Rotation2d.kZero),
              new SwerveModuleState(2.18, Rotation2d.kZero)
            };
        stator = new double[] {65, 65, 65, 65};
        imuMag = 4.2;
        battV = 10.6;
        supplyI = 95.0;
      } else if (i < 55) {
        // Symmetric 4-wheel slip: high motor current + rising wheel speed, low IMU accel.
        double v = 1.5 + 0.16 * (i - 40);
        mods = uniform(v);
        stator = new double[] {95, 95, 95, 95};
        imuMag = 2.0;
        battV = 9.9;
        supplyI = 115.0;
      } else if (i < 70) {
        // Clean high-grip recovery with IMU.
        double v = 1.0 + 0.18 * (i - 55);
        mods = uniform(v);
        stator = new double[] {95, 95, 95, 95};
        imuMag = 8.8;
        battV = 11.8;
        supplyI = 45.0;
      } else {
        // Clean no-IMU recovery.
        double v = 1.2 + 0.12 * (i - 70);
        mods = uniform(v);
        stator = new double[] {85, 85, 85, 85};
        imuMag = Double.NaN;
        battV = 12.3;
        supplyI = 20.0;
      }

      grip.update(mods, stator, loads, omega, imuMag, dt);
      double budget = batt.update(battV, supplyI);
      double[] tcs = grip.getWheelGripScale();
      rows.add(
          String.join(
              ",",
              "run",
              String.valueOf(i),
              fmt(grip.getEstimatedMu()),
              fmt(tcs[0]),
              fmt(tcs[1]),
              fmt(tcs[2]),
              fmt(tcs[3]),
              fmt(budget),
              fmt(batt.getEstimatedResistanceOhm()),
              fmt(batt.getEstimatedVocV())));
    }

    // Accumulate >= 25 m driven distance so finishSessionAndComputePersistedMu exercises blending.
    SwerveModuleState[] cruiseMods = uniform(3.0);
    double[] cruiseStator = {40, 40, 40, 40};
    for (int i = 0; i < 420; i++) {
      grip.update(cruiseMods, cruiseStator, loads, 0.0, 0.0, dt);
    }

    double persisted = grip.finishSessionAndComputePersistedMu(0.95);
    rows.add(
        String.join(
            ",",
            "persist",
            "500",
            fmt(persisted),
            "0",
            "0",
            "0",
            "0",
            fmt(batt.getCurrentBudgetA()),
            fmt(batt.getEstimatedResistanceOhm()),
            fmt(batt.getEstimatedVocV())));

    assertMatchesGolden("online_estimators_golden.csv", rows, kTol);
  }

  private static SwerveModuleState[] uniform(double speed) {
    return new SwerveModuleState[] {
      new SwerveModuleState(speed, Rotation2d.kZero),
      new SwerveModuleState(speed, Rotation2d.kZero),
      new SwerveModuleState(speed, Rotation2d.kZero),
      new SwerveModuleState(speed, Rotation2d.kZero)
    };
  }
}
