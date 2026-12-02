// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * Stress-tests the swerve dynamics, online grip/battery estimators, and slip-aware pose estimator
 * under realistic FRC sensor noise (IMU vibration + bias, gyro rate noise, encoder jitter, current
 * ripple, battery voltage noise, and noisy/outlier vision frames).
 */
class NoisySensorsStressTest {
  private static ChassisProfile profile() {
    double tx = Units.inchesToMeters(11.125);
    double ty = Units.inchesToMeters(10.875);
    return ChassisProfile.builder()
        .massKg(68.04)
        .moduleLocations(
            new Translation2d(tx, ty),
            new Translation2d(tx, -ty),
            new Translation2d(-tx, ty),
            new Translation2d(-tx, -ty))
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .driveGearRatio(7.03)
        .driveMotor(DCMotor.getKrakenX60Foc(1))
        .statorCurrentLimitAmps(80.0)
        .supplyCurrentLimitAmps(60.0)
        .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
        .build();
  }

  @Test
  void gripAndBatteryEstimatorsStayStableUnderRealisticSensorNoise() {
    Random rng = new Random(42);
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveSetpointGenerator gen = new SwerveSetpointGenerator(p, kin);
    GripEstimator grip = new GripEstimator(p);
    BatteryBudget battery = new BatteryBudget();

    Rotation2d[] zeros = {Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero};
    SwerveSetpoint sp = SwerveSetpoint.stationary(zeros, p.massKg());

    double trueR = 0.018;
    double trueVoc = 12.5;
    double trueVx = 0.0;
    double dt = 0.02;

    // 250 loops (5 seconds) of normal driving + reversals with realistic noise on every sensor.
    for (int step = 0; step < 250; step++) {
      double targetVx = (step < 100) ? 3.5 : (step < 180 ? -3.0 : 0.0);
      double prevVx = trueVx;

      // Noisy battery voltage with fluctuating 50 +/- 15 A background mechanism load
      double bgLoad = 50.0 + 15.0 * rng.nextGaussian();
      double trueDriveI = Math.max(0.0, sp.estimatedDrivetrainSupplyCurrentA);
      double noisyBattV =
          MathUtil.clamp(
              trueVoc - (bgLoad + trueDriveI) * trueR + 0.15 * rng.nextGaussian(), 7.0, 13.0);
      double noisyDriveI = Math.max(0.0, trueDriveI + 2.5 * rng.nextGaussian());

      double budgetA = battery.update(noisyBattV, noisyDriveI);
      sp =
          gen.generate(
              sp,
              new ChassisSpeeds(targetVx, 0.0, 0.0),
              dt,
              noisyBattV,
              grip.getEstimatedMu(),
              budgetA,
              grip.getWheelGripScale());

      trueVx = sp.chassisSpeeds.vxMetersPerSecond;
      double trueAx = (trueVx - prevVx) / dt;

      // Inject realistic IMU vibration (0.45 m/s^2 1-sigma) + 0.25 m/s^2 bias, gyro noise, encoder
      // jitter, and stator current noise
      double noisyImuAx = trueAx + 0.25 + 0.45 * rng.nextGaussian();
      double noisyImuAy = -0.15 + 0.45 * rng.nextGaussian();
      double noisyOmega = 0.03 * rng.nextGaussian();

      SwerveModuleState[] noisyStates = new SwerveModuleState[4];
      double[] noisyStatorA = new double[4];
      for (int i = 0; i < 4; i++) {
        noisyStates[i] =
            new SwerveModuleState(
                sp.moduleStates[i].speedMetersPerSecond + 0.06 * rng.nextGaussian(),
                sp.moduleStates[i].angle.plus(Rotation2d.fromDegrees(0.5 * rng.nextGaussian())));
        double trueStator = Math.abs(sp.wheelFeedforwardNewtons[i] * p.statorAmpsPerNewton());
        noisyStatorA[i] = Math.max(0.0, trueStator + 2.5 * rng.nextGaussian());
      }

      grip.update(
          noisyStates,
          noisyStatorA,
          sp.wheelNormalLoadsN,
          noisyOmega,
          Math.hypot(noisyImuAx, noisyImuAy),
          dt);

      assertTrue(Double.isFinite(grip.getEstimatedMu()));
      assertTrue(Double.isFinite(battery.getEstimatedResistanceOhm()));
      assertTrue(Double.isFinite(sp.chassisSpeeds.vxMetersPerSecond));
    }

    // Under clean driving with realistic noise, mu must NOT falsely collapse to the 0.55 floor.
    assertTrue(
        grip.getEstimatedMu() >= 0.80,
        "Grip mu falsely collapsed under sensor noise: " + grip.getEstimatedMu());
    // Battery resistance estimate must remain physically plausible despite noisy background loads.
    assertTrue(
        battery.getEstimatedResistanceOhm() >= 0.010
            && battery.getEstimatedResistanceOhm() <= 0.040,
        "Battery R diverged under noise: " + battery.getEstimatedResistanceOhm());
  }

  @Test
  void slipAwarePoseEstimatorHandlesNoisyImuAndVisionOutliers() {
    Random rng = new Random(123);
    ChassisProfile p = profile();
    SwerveDriveKinematics kin = new SwerveDriveKinematics(p.moduleLocations());
    SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(
            kin, Rotation2d.kZero, positions, new Pose2d(2.0, 4.0, Rotation2d.kZero));

    double dt = 0.02;
    double trueX = 2.0;
    double trueY = 4.0;
    double trueVx = 0.0;
    double sqErrSum = 0.0;
    int samples = 0;

    for (int step = 1; step <= 200; step++) {
      double t = step * dt;
      double prevVx = trueVx;
      trueVx =
          (step < 80)
              ? Math.min(3.0, step * 0.06)
              : (step < 140 ? 3.0 : Math.max(0.0, 3.0 - (step - 140) * 0.08));
      double trueAx = (trueVx - prevVx) / dt;
      trueX += trueVx * dt;

      // Wheel odometry with small jitter
      for (int i = 0; i < 4; i++) {
        double dist = positions[i].distanceMeters + trueVx * dt + 0.002 * rng.nextGaussian();
        positions[i] =
            new SwerveModulePosition(dist, Rotation2d.fromDegrees(0.4 * rng.nextGaussian()));
      }
      Rotation2d noisyGyro = Rotation2d.fromDegrees(0.15 * rng.nextGaussian());
      // Noisy IMU accel: 0.45 m/s^2 vibration + 0.2 m/s^2 bias
      double noisyAx = trueAx + 0.2 + 0.45 * rng.nextGaussian();
      double noisyAy = -0.15 + 0.45 * rng.nextGaussian();

      est.updateWithTime(t, noisyGyro, positions, noisyAx, noisyAy);

      // Every 3rd loop (~16 Hz), inject noisy vision + occasional huge 2.0m outlier spike
      if (step % 3 == 0) {
        boolean outlier = (step % 30 == 0);
        double vxMeas = trueX + (outlier ? 2.0 : 0.08 * rng.nextGaussian());
        double vyMeas = trueY + (outlier ? -1.8 : 0.08 * rng.nextGaussian());
        Rotation2d vYaw = Rotation2d.fromDegrees(outlier ? 35.0 : 2.5 * rng.nextGaussian());
        VisionMeasurement vm =
            new VisionMeasurement(
                new Pose2d(vxMeas, vyMeas, vYaw),
                Math.max(0.02, t - 0.04),
                0,
                new Transform2d(-0.34, 0.04, Rotation2d.kPi),
                2,
                3.0,
                0.05,
                new Translation2d(trueX - 3.0, trueY),
                true,
                0.0,
                1.0);
        boolean accepted = est.addVisionMeasurement(vm);
        if (outlier) {
          assertFalse(accepted, "2.0 m vision outlier should have been gated out");
        }
      }

      Pose2d pEst = est.getEstimatedPosition();
      double err = Math.hypot(pEst.getX() - trueX, pEst.getY() - trueY);
      sqErrSum += err * err;
      samples++;
    }

    double rmsErr = Math.sqrt(sqErrSum / samples);
    assertTrue(rmsErr < 0.15, "Pose RMS error under noisy IMU + vision too high: " + rmsErr);
  }
}
