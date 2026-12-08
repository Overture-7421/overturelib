// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.CollisionDetector;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.Objects;

/**
 * Pure in-process closed-loop swerve drivetrain dynamics module.
 *
 * <p>Consolidates measured acceleration filtering, collision detection, online carpet grip
 * estimation, battery current budgeting, sustained-stall protection, directional closed-loop
 * setpoint anti-windup, traction/COM-constrained setpoint generation, and single-pass per-wheel
 * feedforward resolution behind one deterministic interface.
 */
public final class DrivetrainDynamics {
  private static final Rotation2d[] kXModeAngles = {
    Rotation2d.fromDegrees(45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(45)
  };

  // Stall protection: cap supply current if commanding fast travel while pinned against a wall.
  private static final double kStallCommandSpeedThresholdMps = 1.0;
  private static final double kStallMeasuredSpeedThresholdMps = 0.25;
  private static final double kStallDurationTriggerSeconds = 0.25;
  private static final double kStallSupplyBudgetCapAmps = 55.0;

  // Sensor filtering & grip update gating.
  private static final double kCollisionThresholdGs = 1.5;
  private static final double kCollisionHoldSeconds = 0.25;
  private static final double kAccelFilterTimeConstantSeconds = 0.02;
  private static final double kMinGripUpdateBatteryVolts = 8.0;

  // Setpoint anti-windup (re-anchoring): caps how far the internal setpoint can outrun measured
  // wheel velocity so braking and reversals stay immediate without fighting accumulated error.
  private static final double kCollisionReanchorBlend = 0.65;
  private static final double kPivotDriftTriggerMps = 1.2;
  private static final double kPivotDriftBlendGain = 0.35;
  private static final double kPivotDriftMaxBlend = 0.40;
  private static final double kStopGoalThresholdMps = 0.06;
  private static final double kStopLeadCapMps = 0.14;
  private static final double kForwardLeadCapMps = 0.55;
  private static final double kCrossTrackDecay = 0.55;
  private static final double kCrossTrackCapMps = 0.25;
  private static final double kStopOmegaThresholdRadPerSec = 0.08;
  private static final double kStopOmegaLeadCapRadPerSec = 0.22;
  private static final double kOmegaLeadCapRadPerSec = 0.90;

  // Per-wheel feedforward clamping.
  private static final double kBrakingDragCancelMinPowerW = 5.0;
  private static final double kMinWheelGripLimitAmps = 12.0;
  private static final double kMinSupplyBudgetScale = 0.15;
  private static final double kMaxFeedforwardVolts = 4.0;

  /** Ready-to-send closed-loop command for a single swerve module. */
  public record ModuleCommand(
      SwerveModuleState targetState,
      double azimuthVelocityRadPerSec,
      double wheelAccelMps2,
      double feedforwardStatorAmps,
      double feedforwardVolts) {}

  /** Output of one {@link #step} call: feasible chassis speeds, module commands, and state. */
  public record StepResult(
      ChassisSpeeds setpointSpeeds,
      ModuleCommand[] moduleCommands,
      double estimatedMu,
      double estimatedBatteryResistanceOhm,
      double currentBudgetA,
      boolean colliding,
      double estimatedSupplyCurrentA) {}

  private final ChassisProfile profile;
  private final SwerveDriveKinematics kinematics;
  private final SwerveSetpointGenerator setpointGenerator;
  private final GripEstimator gripEstimator;
  private final BatteryBudget batteryBudget;
  private final CollisionDetector collisionDetector =
      new CollisionDetector(kCollisionThresholdGs, kCollisionHoldSeconds);
  private final double brakeDragKSAmps;
  private final double brakeDragKVAmpsPerWheelRps;

  private SwerveSetpoint currentSetpoint;
  private double filteredAccelX = 0.0;
  private double filteredAccelY = 0.0;
  private double stallDurationSeconds = 0.0;

  public DrivetrainDynamics(
      ChassisProfile profile,
      SwerveDriveKinematics kinematics,
      double batteryVoltageFloorV,
      double minBudgetA,
      double maxBudgetA,
      double brakeDragKSAmps,
      double brakeDragKVAmpsPerWheelRps,
      Rotation2d[] initialModuleAngles) {
    this.profile = Objects.requireNonNull(profile, "profile");
    this.kinematics = Objects.requireNonNull(kinematics, "kinematics");
    this.setpointGenerator = new SwerveSetpointGenerator(profile, kinematics);
    this.gripEstimator = new GripEstimator(profile);
    this.batteryBudget = new BatteryBudget(batteryVoltageFloorV, minBudgetA, maxBudgetA);
    this.brakeDragKSAmps = Math.max(0.0, brakeDragKSAmps);
    this.brakeDragKVAmpsPerWheelRps = Math.max(0.0, brakeDragKVAmpsPerWheelRps);
    this.currentSetpoint =
        SwerveSetpoint.stationary(
            Objects.requireNonNull(initialModuleAngles, "initialModuleAngles"), profile.massKg());
  }

  public void observeSensors(
      SwerveModuleState[] measuredStates,
      ChassisSpeeds measuredSpeeds,
      ChassisAccels measuredAccels,
      double[] driveStatorCurrentsA,
      double[] driveSupplyCurrentsA,
      double batteryVoltageV,
      double gyroOmegaRadPerSec,
      Translation2d imuLinearAccelRobot,
      double dtSeconds,
      double timestampSeconds) {
    double ax = imuLinearAccelRobot != null ? imuLinearAccelRobot.getX() : Double.NaN;
    double ay = imuLinearAccelRobot != null ? imuLinearAccelRobot.getY() : Double.NaN;
    double accelMag =
        (Double.isFinite(ax) && Double.isFinite(ay)) ? Math.hypot(ax, ay) : Double.NaN;

    if (Double.isFinite(accelMag)) {
      collisionDetector.update(accelMag / ChassisProfile.kGravityMps2, timestampSeconds);
    }

    double rawAx =
        Double.isFinite(ax)
            ? ax
            : measuredAccels.axMetersPerSecondSquared
                - measuredSpeeds.omegaRadiansPerSecond * measuredSpeeds.vyMetersPerSecond;
    double rawAy =
        Double.isFinite(ay)
            ? ay
            : measuredAccels.ayMetersPerSecondSquared
                + measuredSpeeds.omegaRadiansPerSecond * measuredSpeeds.vxMetersPerSecond;
    double accelAlpha =
        MathUtil.clamp(dtSeconds / (kAccelFilterTimeConstantSeconds + dtSeconds), 0.25, 0.75);
    filteredAccelX += accelAlpha * (rawAx - filteredAccelX);
    filteredAccelY += accelAlpha * (rawAy - filteredAccelY);
    double effectiveAccelMag =
        Double.isFinite(accelMag) ? accelMag : Math.hypot(filteredAccelX, filteredAccelY);

    if (!Double.isFinite(accelMag)) {
      collisionDetector.update(effectiveAccelMag / ChassisProfile.kGravityMps2, timestampSeconds);
    }

    if (!collisionDetector.isColliding(timestampSeconds)
        && batteryVoltageV >= kMinGripUpdateBatteryVolts) {
      gripEstimator.update(
          measuredStates,
          driveStatorCurrentsA,
          currentSetpoint.wheelNormalLoadsN,
          gyroOmegaRadPerSec,
          accelMag,
          dtSeconds);
    }

    double totalDriveSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      totalDriveSupplyA += Math.max(0.0, driveSupplyCurrentsA[i]);
    }
    batteryBudget.update(batteryVoltageV, totalDriveSupplyA);
  }

  public StepResult step(
      ChassisSpeeds desiredSpeeds,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean xMode,
      double batteryVoltageV,
      double dtSeconds,
      double timestampSeconds) {
    Translation2d cor = centerOfRotation != null ? centerOfRotation : Translation2d.kZero;
    boolean colliding = collisionDetector.isColliding(timestampSeconds);

    if (xMode) {
      stallDurationSeconds = 0.0;
      SwerveModuleState[] xStates = new SwerveModuleState[4];
      ModuleCommand[] cmds = new ModuleCommand[4];
      for (int i = 0; i < 4; i++) {
        xStates[i] = new SwerveModuleState(0.0, kXModeAngles[i]);
        cmds[i] = new ModuleCommand(xStates[i], 0.0, 0.0, 0.0, 0.0);
      }
      currentSetpoint =
          new SwerveSetpoint(
              new ChassisSpeeds(),
              xStates,
              new double[4],
              new double[4],
              currentSetpoint.wheelNormalLoadsN,
              0.0);
      return new StepResult(
          currentSetpoint.chassisSpeeds,
          cmds,
          gripEstimator.getEstimatedMu(),
          batteryBudget.getEstimatedResistanceOhm(),
          batteryBudget.getCurrentBudgetA(),
          colliding,
          0.0);
    }

    double mu = gripEstimator.getEstimatedMu();
    double[] gripScale = gripEstimator.getWheelGripScale();
    double effectiveBudgetA =
        computeEffectiveSupplyBudgetA(desiredSpeeds, measuredSpeeds, dtSeconds);

    SwerveSetpoint seedSetpoint = reanchorSetpoint(desiredSpeeds, measuredSpeeds, cor, colliding);
    currentSetpoint =
        setpointGenerator.generate(
            seedSetpoint,
            desiredSpeeds,
            dtSeconds,
            batteryVoltageV,
            mu,
            effectiveBudgetA,
            gripScale,
            cor);

    ModuleCommand[] commands =
        resolveModuleCommands(currentSetpoint, batteryVoltageV, mu, gripScale, effectiveBudgetA);

    return new StepResult(
        currentSetpoint.chassisSpeeds,
        commands,
        mu,
        batteryBudget.getEstimatedResistanceOhm(),
        batteryBudget.getCurrentBudgetA(),
        colliding,
        currentSetpoint.estimatedDrivetrainSupplyCurrentA);
  }

  private double computeEffectiveSupplyBudgetA(
      ChassisSpeeds desiredSpeeds, ChassisSpeeds measuredSpeeds, double dtSeconds) {
    double budgetA = batteryBudget.getCurrentBudgetA();
    double measSpeed =
        Math.hypot(measuredSpeeds.vxMetersPerSecond, measuredSpeeds.vyMetersPerSecond);
    double desSpeed = Math.hypot(desiredSpeeds.vxMetersPerSecond, desiredSpeeds.vyMetersPerSecond);
    if (desSpeed > kStallCommandSpeedThresholdMps && measSpeed < kStallMeasuredSpeedThresholdMps) {
      stallDurationSeconds += dtSeconds;
    } else {
      stallDurationSeconds = 0.0;
    }
    if (stallDurationSeconds >= kStallDurationTriggerSeconds) {
      budgetA = Math.min(budgetA, kStallSupplyBudgetCapAmps);
    }
    return budgetA;
  }

  private SwerveSetpoint reanchorSetpoint(
      ChassisSpeeds desired,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean colliding) {
    ChassisSpeeds sp = currentSetpoint.chassisSpeeds;
    if (centerOfRotation.getNorm() > 1e-4) {
      return reanchorLockedPivot(sp, measuredSpeeds, centerOfRotation, colliding);
    }
    if (colliding) {
      return reanchorOnCollision(sp, measuredSpeeds);
    }

    Translation2d clampedLinear = clampLinearVelocityLead(sp, desired, measuredSpeeds);
    double anchoredOm =
        clampAngularVelocityLead(
            sp.omegaRadiansPerSecond,
            desired.omegaRadiansPerSecond,
            measuredSpeeds.omegaRadiansPerSecond);
    if (Math.hypot(
                clampedLinear.getX() - sp.vxMetersPerSecond,
                clampedLinear.getY() - sp.vyMetersPerSecond)
            < 1e-3
        && Math.abs(anchoredOm - sp.omegaRadiansPerSecond) < 1e-3) {
      return currentSetpoint;
    }
    return rebuildAnchoredSetpoint(
        new ChassisSpeeds(clampedLinear.getX(), clampedLinear.getY(), anchoredOm));
  }

  private SwerveSetpoint reanchorLockedPivot(
      ChassisSpeeds sp,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean colliding) {
    double vErr =
        Math.hypot(
            sp.vxMetersPerSecond - measuredSpeeds.vxMetersPerSecond,
            sp.vyMetersPerSecond - measuredSpeeds.vyMetersPerSecond);
    if (!colliding && vErr <= kPivotDriftTriggerMps) {
      return currentSetpoint;
    }
    ChassisSpeeds spPivot = toPointSpeeds(sp, centerOfRotation);
    ChassisSpeeds measPivot = toPointSpeeds(measuredSpeeds, centerOfRotation);
    double blend =
        colliding
            ? kCollisionReanchorBlend
            : Math.min(kPivotDriftMaxBlend, (vErr - kPivotDriftTriggerMps) * kPivotDriftBlendGain);
    ChassisSpeeds anchoredPivot =
        new ChassisSpeeds(
            spPivot.vxMetersPerSecond
                + blend * (measPivot.vxMetersPerSecond - spPivot.vxMetersPerSecond),
            spPivot.vyMetersPerSecond
                + blend * (measPivot.vyMetersPerSecond - spPivot.vyMetersPerSecond),
            spPivot.omegaRadiansPerSecond
                + blend * (measPivot.omegaRadiansPerSecond - spPivot.omegaRadiansPerSecond));
    return rebuildAnchoredSetpoint(toChassisCenterSpeeds(anchoredPivot, centerOfRotation));
  }

  private SwerveSetpoint reanchorOnCollision(ChassisSpeeds sp, ChassisSpeeds measured) {
    return rebuildAnchoredSetpoint(
        new ChassisSpeeds(
            sp.vxMetersPerSecond
                + kCollisionReanchorBlend * (measured.vxMetersPerSecond - sp.vxMetersPerSecond),
            sp.vyMetersPerSecond
                + kCollisionReanchorBlend * (measured.vyMetersPerSecond - sp.vyMetersPerSecond),
            sp.omegaRadiansPerSecond
                + kCollisionReanchorBlend
                    * (measured.omegaRadiansPerSecond - sp.omegaRadiansPerSecond)));
  }

  /**
   * Projects setpoint-minus-measured velocity onto the goal direction and perpendicular cross-track
   * axis so forward lead stays bounded while reversals and braking drop immediately.
   */
  private static Translation2d clampLinearVelocityLead(
      ChassisSpeeds sp, ChassisSpeeds desired, ChassisSpeeds measured) {
    double errX = sp.vxMetersPerSecond - measured.vxMetersPerSecond;
    double errY = sp.vyMetersPerSecond - measured.vyMetersPerSecond;
    double goalX = desired.vxMetersPerSecond - measured.vxMetersPerSecond;
    double goalY = desired.vyMetersPerSecond - measured.vyMetersPerSecond;
    double goalMag = Math.hypot(goalX, goalY);

    double newErrX;
    double newErrY;
    if (goalMag < kStopGoalThresholdMps) {
      double errMag = Math.hypot(errX, errY);
      double scale = errMag > kStopLeadCapMps ? kStopLeadCapMps / errMag : 1.0;
      newErrX = errX * scale;
      newErrY = errY * scale;
    } else {
      double gx = goalX / goalMag;
      double gy = goalY / goalMag;
      double px = -gy;
      double py = gx;
      double along = errX * gx + errY * gy;
      double perp = errX * px + errY * py;
      double clampedAlong = MathUtil.clamp(along, 0.0, Math.min(goalMag, kForwardLeadCapMps));
      double clampedPerp =
          MathUtil.clamp(perp * kCrossTrackDecay, -kCrossTrackCapMps, kCrossTrackCapMps);
      newErrX = clampedAlong * gx + clampedPerp * px;
      newErrY = clampedAlong * gy + clampedPerp * py;
    }
    return new Translation2d(
        measured.vxMetersPerSecond + newErrX, measured.vyMetersPerSecond + newErrY);
  }

  private static double clampAngularVelocityLead(
      double spOmega, double desiredOmega, double measuredOmega) {
    double errOm = spOmega - measuredOmega;
    double goalOm = desiredOmega - measuredOmega;
    double newErrOm;
    if (Math.abs(goalOm) < kStopOmegaThresholdRadPerSec) {
      newErrOm = MathUtil.clamp(errOm, -kStopOmegaLeadCapRadPerSec, kStopOmegaLeadCapRadPerSec);
    } else if (errOm * goalOm < 0.0) {
      newErrOm = 0.0;
    } else {
      double maxOmLead = Math.min(Math.abs(goalOm), kOmegaLeadCapRadPerSec);
      newErrOm = MathUtil.clamp(errOm, -maxOmLead, maxOmLead);
    }
    return measuredOmega + newErrOm;
  }

  private SwerveSetpoint rebuildAnchoredSetpoint(ChassisSpeeds anchored) {
    SwerveModuleState[] anchoredMods = kinematics.toSwerveModuleStates(anchored);
    for (int i = 0; i < 4; i++) {
      if (Math.abs(anchoredMods[i].speedMetersPerSecond) < 1e-3) {
        anchoredMods[i] = new SwerveModuleState(0.0, currentSetpoint.moduleStates[i].angle);
      } else {
        anchoredMods[i].optimize(currentSetpoint.moduleStates[i].angle);
      }
    }
    return new SwerveSetpoint(
        anchored,
        anchoredMods,
        currentSetpoint.wheelFeedforwardNewtons,
        currentSetpoint.wheelFeedforwardAccelMps2,
        currentSetpoint.wheelNormalLoadsN,
        currentSetpoint.estimatedDrivetrainSupplyCurrentA,
        currentSetpoint.azimuthVelocitiesRadPerSec);
  }

  private ModuleCommand[] resolveModuleCommands(
      SwerveSetpoint setpoint,
      double batteryVoltageV,
      double mu,
      double[] gripTrim,
      double effectiveBudgetA) {
    double ampsPerNewton = profile.statorAmpsPerNewton();
    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double motorROhms = profile.driveMotorResistanceOhms();
    double wheelCirc = Math.PI * 2.0 * profile.wheelRadiusMeters();
    double battV = MathUtil.clamp(batteryVoltageV, 6.0, 14.0);
    double statorCeilingA = profile.statorCurrentLimitAmps();

    double[] liveLoadsN =
        WeightTransferModel.computeNormalLoads(
            profile, profile.currentCenterOfMass(), filteredAccelX, filteredAccelY);

    double[] ffAmps = new double[4];
    double totalPosSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      double rawAmps = setpoint.wheelFeedforwardNewtons[i] * ampsPerNewton;
      double wheelVel = setpoint.moduleStates[i].speedMetersPerSecond;
      if (rawAmps * wheelVel < -kBrakingDragCancelMinPowerW) {
        double wheelRpsAbs = Math.abs(wheelVel) / wheelCirc;
        rawAmps -=
            Math.copySign(brakeDragKSAmps + brakeDragKVAmpsPerWheelRps * wheelRpsAbs, wheelVel);
      }
      double trim = gripTrim != null ? gripTrim[i] : 1.0;
      double gripLimitN = SwerveSetpointGenerator.kTractionMargin * mu * liveLoadsN[i] * trim;
      double gripLimitA =
          MathUtil.clamp(gripLimitN * ampsPerNewton, kMinWheelGripLimitAmps, statorCeilingA);
      ffAmps[i] = MathUtil.clamp(rawAmps, -gripLimitA, gripLimitA);

      if (ffAmps[i] * wheelVel > 0.0) {
        totalPosSupplyA +=
            profile.estimateSupplyCurrentAmps(ffAmps[i] * newtonsPerAmp, wheelVel, battV);
      }
    }

    double supplyScale =
        (Double.isFinite(effectiveBudgetA) && totalPosSupplyA > effectiveBudgetA + 1e-3)
            ? MathUtil.clamp(effectiveBudgetA / totalPosSupplyA, kMinSupplyBudgetScale, 1.0)
            : 1.0;

    ModuleCommand[] commands = new ModuleCommand[4];
    for (int i = 0; i < 4; i++) {
      double wheelVel = setpoint.moduleStates[i].speedMetersPerSecond;
      double amps = ffAmps[i];
      if (supplyScale < 1.0 && amps * wheelVel > 0.0) {
        amps *= supplyScale;
      }
      double volts = MathUtil.clamp(amps * motorROhms, -kMaxFeedforwardVolts, kMaxFeedforwardVolts);
      commands[i] =
          new ModuleCommand(
              setpoint.moduleStates[i],
              setpoint.azimuthVelocitiesRadPerSec[i],
              setpoint.wheelFeedforwardAccelMps2[i],
              amps,
              volts);
    }
    return commands;
  }

  private static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d centerOfRotationMeters) {
    double px = centerOfRotationMeters.getX();
    double py = centerOfRotationMeters.getY();
    return new ChassisSpeeds(
        pointSpeeds.vxMetersPerSecond + pointSpeeds.omegaRadiansPerSecond * py,
        pointSpeeds.vyMetersPerSecond - pointSpeeds.omegaRadiansPerSecond * px,
        pointSpeeds.omegaRadiansPerSecond);
  }

  private static ChassisSpeeds toPointSpeeds(
      ChassisSpeeds centerSpeeds, Translation2d pointInRobotMeters) {
    double px = pointInRobotMeters.getX();
    double py = pointInRobotMeters.getY();
    return new ChassisSpeeds(
        centerSpeeds.vxMetersPerSecond - centerSpeeds.omegaRadiansPerSecond * py,
        centerSpeeds.vyMetersPerSecond + centerSpeeds.omegaRadiansPerSecond * px,
        centerSpeeds.omegaRadiansPerSecond);
  }

  public boolean isColliding(double timestampSeconds) {
    return collisionDetector.isColliding(timestampSeconds);
  }

  public double getEstimatedMu() {
    return gripEstimator.getEstimatedMu();
  }

  public void setEstimatedMu(double mu) {
    gripEstimator.setEstimatedMu(mu);
  }

  public void resetEstimatedMu() {
    gripEstimator.resetEstimatedMu();
  }

  public double finishSessionAndComputePersistedMu(double previousSavedMu) {
    return gripEstimator.finishSessionAndComputePersistedMu(previousSavedMu);
  }

  public double getEstimatedBatteryResistanceOhm() {
    return batteryBudget.getEstimatedResistanceOhm();
  }

  public double getCurrentBudgetA() {
    return batteryBudget.getCurrentBudgetA();
  }

  public ChassisSpeeds getCurrentSetpointSpeeds() {
    return currentSetpoint.chassisSpeeds;
  }

  public SwerveSetpoint getCurrentSetpoint() {
    return currentSetpoint;
  }

  public double getBrakeDragKSAmps() {
    return brakeDragKSAmps;
  }

  public double getBrakeDragKVAmpsPerWheelRps() {
    return brakeDragKVAmpsPerWheelRps;
  }
}
