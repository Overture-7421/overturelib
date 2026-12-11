// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Package-private setpoint anti-windup and post-collision re-anchoring helper owned by {@link
 * DrivetrainDynamics}.
 */
final class SetpointReanchor {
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

  private final SwerveDriveKinematics kinematics;

  /**
   * Constructs a setpoint re-anchoring helper using {@code kinematics}.
   *
   * @param kinematics matching 4-module swerve kinematics
   */
  SetpointReanchor(SwerveDriveKinematics kinematics) {
    this.kinematics = kinematics;
  }

  /**
   * Returns a re-anchored seed setpoint bounding forward lead during normal driving, pulling back
   * on collision, or gently correcting locked-pivot drift.
   *
   * @param currentSetpoint previous feasible setpoint
   * @param desired requested robot-relative velocities
   * @param measuredSpeeds measured robot-relative velocities
   * @param centerOfRotation active robot-frame pivot point, in meters
   * @param colliding {@code true} while a collision hold window is active
   * @return seed setpoint fed into {@link SwerveSetpointGenerator}
   */
  SwerveSetpoint reanchor(
      SwerveSetpoint currentSetpoint,
      ChassisSpeeds desired,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean colliding) {
    ChassisSpeeds sp = currentSetpoint.chassisSpeeds;
    if (centerOfRotation.getNorm() > 1e-4) {
      return reanchorLockedPivot(currentSetpoint, sp, measuredSpeeds, centerOfRotation, colliding);
    }
    if (colliding) {
      return reanchorOnCollision(currentSetpoint, sp, measuredSpeeds);
    }

    Translation2d clampedLinear = clampLinearVelocityLead(sp, desired, measuredSpeeds);
    double anchoredOm =
        clampAngularVelocityLead(
            sp.omegaRadiansPerSecond,
            desired.omegaRadiansPerSecond,
            measuredSpeeds.omegaRadiansPerSecond);
    if (TractionMath.norm(
                clampedLinear.getX() - sp.vxMetersPerSecond,
                clampedLinear.getY() - sp.vyMetersPerSecond)
            < 1e-3
        && Math.abs(anchoredOm - sp.omegaRadiansPerSecond) < 1e-3) {
      return currentSetpoint;
    }
    return rebuildAnchoredSetpoint(
        currentSetpoint,
        new ChassisSpeeds(clampedLinear.getX(), clampedLinear.getY(), anchoredOm),
        desired);
  }

  /** Re-anchors speeds in the pivot frame when locked-pivot drift or a collision occurs. */
  private SwerveSetpoint reanchorLockedPivot(
      SwerveSetpoint currentSetpoint,
      ChassisSpeeds sp,
      ChassisSpeeds measuredSpeeds,
      Translation2d centerOfRotation,
      boolean colliding) {
    double vErr =
        TractionMath.norm(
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
    return rebuildAnchoredSetpoint(
        currentSetpoint, toChassisCenterSpeeds(anchoredPivot, centerOfRotation), null);
  }

  /** Blends the setpoint sharply toward measured speeds during an impact. */
  private SwerveSetpoint reanchorOnCollision(
      SwerveSetpoint currentSetpoint, ChassisSpeeds sp, ChassisSpeeds measured) {
    return rebuildAnchoredSetpoint(
        currentSetpoint,
        new ChassisSpeeds(
            sp.vxMetersPerSecond
                + kCollisionReanchorBlend * (measured.vxMetersPerSecond - sp.vxMetersPerSecond),
            sp.vyMetersPerSecond
                + kCollisionReanchorBlend * (measured.vyMetersPerSecond - sp.vyMetersPerSecond),
            sp.omegaRadiansPerSecond
                + kCollisionReanchorBlend
                    * (measured.omegaRadiansPerSecond - sp.omegaRadiansPerSecond)),
        null);
  }

  /** Projects setpoint-minus-measured velocity onto goal and cross-track axes to bound lead. */
  private static Translation2d clampLinearVelocityLead(
      ChassisSpeeds sp, ChassisSpeeds desired, ChassisSpeeds measured) {
    double errX = sp.vxMetersPerSecond - measured.vxMetersPerSecond;
    double errY = sp.vyMetersPerSecond - measured.vyMetersPerSecond;
    double goalX = desired.vxMetersPerSecond - measured.vxMetersPerSecond;
    double goalY = desired.vyMetersPerSecond - measured.vyMetersPerSecond;
    double goalMag = TractionMath.norm(goalX, goalY);
    if (goalMag < kStopGoalThresholdMps) {
      double errMag = TractionMath.norm(errX, errY);
      double scale = errMag > kStopLeadCapMps ? kStopLeadCapMps / errMag : 1.0;
      return new Translation2d(
          measured.vxMetersPerSecond + errX * scale, measured.vyMetersPerSecond + errY * scale);
    }
    double gx = goalX / goalMag;
    double gy = goalY / goalMag;
    double px = -gy;
    double py = gx;
    double clampedAlong =
        MathUtil.clamp(errX * gx + errY * gy, 0.0, Math.min(goalMag, kForwardLeadCapMps));
    double clampedPerp =
        MathUtil.clamp(
            (errX * px + errY * py) * kCrossTrackDecay, -kCrossTrackCapMps, kCrossTrackCapMps);
    return new Translation2d(
        measured.vxMetersPerSecond + clampedAlong * gx + clampedPerp * px,
        measured.vyMetersPerSecond + clampedAlong * gy + clampedPerp * py);
  }

  /** Bounds angular velocity lead and snaps back immediately on spin reversals. */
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

  /** Rebuilds wheel velocities for {@code anchored} while holding prior reversal/idle angles. */
  private SwerveSetpoint rebuildAnchoredSetpoint(
      SwerveSetpoint currentSetpoint, ChassisSpeeds anchored, ChassisSpeeds desired) {
    SwerveModuleState[] anchoredMods = kinematics.toSwerveModuleStates(anchored);
    SwerveModuleState[] desiredMods =
        desired != null ? kinematics.toSwerveModuleStates(desired) : null;
    for (int i = 0; i < 4; i++) {
      anchoredMods[i] =
          WheelForceMath.optimizeReversalSafe(
                  anchoredMods[i],
                  currentSetpoint.moduleStates[i],
                  desiredMods != null ? desiredMods[i] : null,
                  0.0)
              .state();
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

  /** Converts velocities at {@code pivot} into equivalent chassis-center velocities. */
  private static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d pivot) {
    return new ChassisSpeeds(
        pointSpeeds.vxMetersPerSecond + pointSpeeds.omegaRadiansPerSecond * pivot.getY(),
        pointSpeeds.vyMetersPerSecond - pointSpeeds.omegaRadiansPerSecond * pivot.getX(),
        pointSpeeds.omegaRadiansPerSecond);
  }

  /** Converts chassis-center velocities into velocities at {@code pivot}. */
  private static ChassisSpeeds toPointSpeeds(ChassisSpeeds centerSpeeds, Translation2d pivot) {
    return new ChassisSpeeds(
        centerSpeeds.vxMetersPerSecond - centerSpeeds.omegaRadiansPerSecond * pivot.getY(),
        centerSpeeds.vyMetersPerSecond + centerSpeeds.omegaRadiansPerSecond * pivot.getX(),
        centerSpeeds.omegaRadiansPerSecond);
  }
}
