// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Computes a virtual target that compensates for the robot's own motion, so a shot taken while
 * driving still converges on the real target.
 *
 * <p>The virtual target is the real target shifted back by the shooter's velocity times the
 * projectile's time of flight, refined until the time of flight settles.
 *
 * <p>When the shooter is not at the robot's center (a turret, or a shooter mounted off to one
 * side), use the overload that takes {@code robotToShooter}. It measures time of flight from the
 * shooter instead of the robot center, and adds the sideways velocity the shooter picks up when the
 * robot spins (omega x r), which the robot center's velocity does not include.
 *
 * <p>Units are SI: meters, meters per second, seconds, radians, radians per second (CCW positive).
 * Robot frame offsets are +X forward, +Y left.
 */
public class TargetingWhileMoving {
  private Translation2d targetLocation = new Translation2d();
  private final InterpolatingTable distanceToTravelTime;
  private final double accelCompFactor;

  /**
   * Constructs a TargetingWhileMoving with the default acceleration compensation factor.
   *
   * @param distanceToTravelTime maps distance in meters to projectile travel time in seconds
   */
  public TargetingWhileMoving(InterpolatingTable distanceToTravelTime) {
    this(distanceToTravelTime, 0.01);
  }

  /**
   * Constructs a TargetingWhileMoving.
   *
   * @param distanceToTravelTime maps distance in meters to projectile travel time in seconds
   * @param accelCompFactor how far ahead, in seconds, acceleration is extrapolated
   */
  public TargetingWhileMoving(InterpolatingTable distanceToTravelTime, double accelCompFactor) {
    this.distanceToTravelTime = distanceToTravelTime;
    this.accelCompFactor = accelCompFactor;
  }

  /**
   * Sets the real (stationary) target location.
   *
   * @param targetLocation the field relative target location
   */
  public void setTargetLocation(Translation2d targetLocation) {
    this.targetLocation = targetLocation;
  }

  /**
   * Returns the virtual target to aim at while moving, measured from the robot center.
   *
   * <p>Correct when the shooter sits at the robot's center. For an offset shooter or turret, use
   * {@link #getMovingTarget(Pose2d, ChassisSpeeds, ChassisAccels, Translation2d)}.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field relative chassis speeds
   * @param fieldRelativeAccel the field relative chassis accelerations
   * @return the field relative virtual target location
   */
  public Translation2d getMovingTarget(
      Pose2d robotPose, ChassisSpeeds fieldRelativeSpeed, ChassisAccels fieldRelativeAccel) {
    return solve(
        robotPose.getTranslation(),
        fieldRelativeSpeed.vxMetersPerSecond,
        fieldRelativeSpeed.vyMetersPerSecond,
        fieldRelativeAccel.axMetersPerSecondSquared,
        fieldRelativeAccel.ayMetersPerSecondSquared);
  }

  /**
   * Returns the virtual target to aim at while moving, measured from the shooter.
   *
   * <p>Time of flight is looked up from the shooter's position, and the shooter's own velocity is
   * used: the chassis velocity plus omega x r from the robot spinning. The acceleration term still
   * uses the chassis acceleration; the shooter's extra centripetal and tangential acceleration is
   * left out because it is tiny once multiplied by {@code accelCompFactor}.
   *
   * <p>Aim from {@link #getShooterLocation} and use the distance from it to the returned point for
   * the shooter tables, so every part of the shot is measured from the same place.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field relative chassis speeds
   * @param fieldRelativeAccel the field relative chassis accelerations
   * @param robotToShooter where the shot leaves from (for a turret, its pivot), in the robot frame:
   *     meters, +X forward, +Y left
   * @return the field relative virtual target location
   */
  public Translation2d getMovingTarget(
      Pose2d robotPose,
      ChassisSpeeds fieldRelativeSpeed,
      ChassisAccels fieldRelativeAccel,
      Translation2d robotToShooter) {
    ChassisSpeeds shooterVelocity =
        getShooterVelocity(robotPose, fieldRelativeSpeed, robotToShooter);
    return solve(
        getShooterLocation(robotPose, robotToShooter),
        shooterVelocity.vxMetersPerSecond,
        shooterVelocity.vyMetersPerSecond,
        fieldRelativeAccel.axMetersPerSecondSquared,
        fieldRelativeAccel.ayMetersPerSecondSquared);
  }

  /**
   * Field position of the shooter.
   *
   * @param robotPose the current robot pose
   * @param robotToShooter shooter offset in the robot frame, meters, +X forward, +Y left
   * @return the field relative shooter location
   */
  public static Translation2d getShooterLocation(Pose2d robotPose, Translation2d robotToShooter) {
    return robotPose.getTranslation().plus(robotToShooter.rotateBy(robotPose.getRotation()));
  }

  /**
   * Field relative velocity of the shooter: the chassis velocity plus omega x r, where r is the
   * shooter offset rotated into the field frame. When the robot only spins, an offset shooter still
   * moves sideways at omega * |r|.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field relative chassis speeds
   * @param robotToShooter shooter offset in the robot frame, meters, +X forward, +Y left
   * @return the shooter's field relative velocity; omega is the chassis omega
   */
  public static ChassisSpeeds getShooterVelocity(
      Pose2d robotPose, ChassisSpeeds fieldRelativeSpeed, Translation2d robotToShooter) {
    Translation2d r = robotToShooter.rotateBy(robotPose.getRotation());
    double omega = fieldRelativeSpeed.omegaRadiansPerSecond;
    return new ChassisSpeeds(
        fieldRelativeSpeed.vxMetersPerSecond - omega * r.getY(),
        fieldRelativeSpeed.vyMetersPerSecond + omega * r.getX(),
        omega);
  }

  /**
   * How fast a turret's robot relative angle must change, in radians per second (CCW positive), to
   * stay on a fixed field point. Multiply by the turret's velocity gain and use it as a feedforward
   * so the turret does not lag while driving past the target or while the chassis turns.
   *
   * <p>This is the exact derivative of atan2(aimPoint - shooter) - robot heading. When the robot
   * only spins it reduces to -omega, which is what a chassis-omega feedforward alone covers.
   *
   * @param shooterLocation field relative shooter (turret pivot) location
   * @param shooterVelocity the shooter's field relative velocity, from {@link #getShooterVelocity}
   * @param aimPoint the field point being aimed at, usually the virtual target
   * @return the rate of the turret's robot relative angle, radians per second
   */
  public static double getTurretAimRate(
      Translation2d shooterLocation, ChassisSpeeds shooterVelocity, Translation2d aimPoint) {
    return getFieldAimRate(shooterLocation, shooterVelocity, aimPoint)
        - shooterVelocity.omegaRadiansPerSecond;
  }

  /**
   * How fast the field angle from the shooter to a fixed point is changing, in radians per second
   * (CCW positive). This is the heading rate to feed forward when aiming with the chassis instead
   * of a turret.
   *
   * @param shooterLocation field relative shooter location
   * @param shooterVelocity the shooter's field relative velocity, from {@link #getShooterVelocity}
   * @param aimPoint the field point being aimed at, usually the virtual target
   * @return the rate of the field angle to the aim point, radians per second
   */
  public static double getFieldAimRate(
      Translation2d shooterLocation, ChassisSpeeds shooterVelocity, Translation2d aimPoint) {
    return getFieldAimRate(shooterLocation, shooterVelocity, aimPoint, 0.0);
  }

  /**
   * Field bearing angular rate with an optional minimum effective range floor ({@code
   * minRangeMeters}) so close-range passes do not amplify velocity or vision jitter.
   */
  public static double getFieldAimRate(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      Translation2d aimPoint,
      double minRangeMeters) {
    double dx = aimPoint.getX() - shooterLocation.getX();
    double dy = aimPoint.getY() - shooterLocation.getY();
    double r2 = dx * dx + dy * dy;
    if (r2 < 1e-9) {
      return 0.0;
    }
    double effR2 = Math.max(minRangeMeters * minRangeMeters, r2);
    // d/dt atan2(dy, dx), with the aim point fixed so d(dx)/dt = -vx and d(dy)/dt = -vy.
    return (dy * shooterVelocity.vxMetersPerSecond - dx * shooterVelocity.vyMetersPerSecond)
        / effR2;
  }

  /**
   * Second derivative of the field angle from the shooter to a fixed point, in radians per second
   * squared (CCW positive): {@code d^2/dt^2 atan2(aimPoint - shooter)}.
   *
   * <p>Combines the exact noise-free geometric Coriolis rate change {@code 2 * omega_ff * (d . v) /
   * r^2} when closing or opening range with the tangential acceleration term {@code (dy * ax - dx *
   * ay) / r^2}.
   *
   * @param shooterLocation field relative shooter location
   * @param shooterVelocity the shooter's field relative velocity
   * @param fieldRelativeAccel field relative linear acceleration (nullable)
   * @param aimPoint the field point being aimed at
   * @return angular acceleration of the field bearing to {@code aimPoint}, in {@code rad/s^2}
   */
  public static double getFieldAimAccel(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      ChassisAccels fieldRelativeAccel,
      Translation2d aimPoint) {
    return getFieldAimAccel(shooterLocation, shooterVelocity, fieldRelativeAccel, aimPoint, 0.0);
  }

  /**
   * Second derivative of the field bearing to a fixed point with an optional minimum effective range
   * floor ({@code minRangeMeters}) to prevent close-range spin spikes.
   */
  public static double getFieldAimAccel(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      ChassisAccels fieldRelativeAccel,
      Translation2d aimPoint,
      double minRangeMeters) {
    double dx = aimPoint.getX() - shooterLocation.getX();
    double dy = aimPoint.getY() - shooterLocation.getY();
    double r2 = dx * dx + dy * dy;
    if (r2 < 1e-4) {
      return 0.0;
    }
    double effR2 = Math.max(minRangeMeters * minRangeMeters, r2);
    double vx = shooterVelocity.vxMetersPerSecond;
    double vy = shooterVelocity.vyMetersPerSecond;
    double omegaFf = (dy * vx - dx * vy) / effR2;
    double coriolis = 2.0 * omegaFf * (dx * vx + dy * vy) / effR2;
    double linTerm = 0.0;
    if (fieldRelativeAccel != null) {
      double ax = fieldRelativeAccel.axMetersPerSecondSquared;
      double ay = fieldRelativeAccel.ayMetersPerSecondSquared;
      if (Double.isFinite(ax) && Double.isFinite(ay)) {
        linTerm = (dy * ax - dx * ay) / effR2;
      }
    }
    return coriolis + linTerm;
  }

  /** The original refinement loop, measured from {@code shooterLocation}. */
  private Translation2d solve(
      Translation2d shooterLocation, double vx, double vy, double ax, double ay) {
    double distanceToTarget = targetLocation.getDistance(shooterLocation);
    double shotTime = distanceToTravelTime.get(distanceToTarget);

    Translation2d movingGoalLocation = new Translation2d();
    Translation2d testGoalLocation;

    for (int i = 0; i < 5; i++) {
      double virtualGoalX = targetLocation.getX() - shotTime * (vx + ax * accelCompFactor);
      double virtualGoalY = targetLocation.getY() - shotTime * (vy + ay * accelCompFactor);
      testGoalLocation = new Translation2d(virtualGoalX, virtualGoalY);

      double distanceToTestGoal = testGoalLocation.getDistance(shooterLocation);
      double newShotTime = distanceToTravelTime.get(distanceToTestGoal);

      if (Math.abs(newShotTime - shotTime) <= 0.010) {
        i = 4;
      }

      if (i == 4) {
        movingGoalLocation = testGoalLocation;
      } else {
        shotTime = newShotTime;
      }
    }

    return movingGoalLocation;
  }
}
