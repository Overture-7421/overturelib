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
   * Constructs a {@code TargetingWhileMoving} solver with the default acceleration lead factor
   * ({@code 0.01 s}). Use this in a shooter or turret subsystem to compute virtual targets while
   * driving.
   *
   * @param distanceToTravelTime lookup table mapping shot distance in meters to projectile flight
   *     time in seconds
   */
  public TargetingWhileMoving(InterpolatingTable distanceToTravelTime) {
    this(distanceToTravelTime, 0.01);
  }

  /**
   * Constructs a {@code TargetingWhileMoving} solver with a custom acceleration extrapolation
   * factor. Use this when tuning how strongly chassis acceleration shifts the virtual target during
   * hard braking or launching.
   *
   * @param distanceToTravelTime lookup table mapping shot distance in meters to projectile flight
   *     time in seconds
   * @param accelCompFactor how far ahead, in seconds, chassis acceleration is extrapolated
   */
  public TargetingWhileMoving(InterpolatingTable distanceToTravelTime, double accelCompFactor) {
    this.distanceToTravelTime = distanceToTravelTime;
    this.accelCompFactor = accelCompFactor;
  }

  /**
   * Sets the real (stationary) field target location that subsequent {@code getMovingTarget(...)}
   * calls compensate around. Call this whenever the target changes (for example, on alliance flip
   * or when switching between scoring and passing targets).
   *
   * @param targetLocation the field-relative target location, in meters
   */
  public void setTargetLocation(Translation2d targetLocation) {
    this.targetLocation = targetLocation;
  }

  /**
   * Returns the virtual field target to aim at while moving, measured from the robot center. Use
   * this for center-mounted shooters when aiming while driving; for an off-center shooter or
   * turret, use {@link #getMovingTarget(Pose2d, ChassisSpeeds, ChassisAccels, Translation2d)}.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field-relative chassis speeds
   * @param fieldRelativeAccel the field-relative chassis accelerations
   * @return the field-relative virtual target location, in meters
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
   * Returns the virtual field target to aim at while moving, measured from an offset shooter or
   * turret pivot. Time of flight is measured from {@link #getShooterLocation} and velocity includes
   * the {@code omega x r} swing from chassis rotation. Use this for turrets or off-center shooters
   * when shooting on the move.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field-relative chassis speeds
   * @param fieldRelativeAccel the field-relative chassis accelerations
   * @param robotToShooter where the shot leaves from (or the turret pivot), in the robot frame:
   *     meters, +X forward, +Y left
   * @return the field-relative virtual target location, in meters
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
   * Returns the shooter's (or turret pivot's) current field position. Use this to compute true
   * range and bearing from an off-center shooter to the virtual target before looking up flywheel
   * speed or hood angle.
   *
   * @param robotPose the current robot pose
   * @param robotToShooter shooter offset in the robot frame, meters, +X forward, +Y left
   * @return the field-relative shooter location, in meters
   */
  public static Translation2d getShooterLocation(Pose2d robotPose, Translation2d robotToShooter) {
    return robotPose.getTranslation().plus(robotToShooter.rotateBy(robotPose.getRotation()));
  }

  /**
   * Returns the field-relative velocity of an off-center shooter ({@code chassisVel + omega x r}).
   * Use this together with {@link #getTurretAimRate} or {@link #getFieldAimRate} so spinning the
   * chassis does not introduce aim lag on an off-center turret or shooter.
   *
   * @param robotPose the current robot pose
   * @param fieldRelativeSpeed the field-relative chassis speeds
   * @param robotToShooter shooter offset in the robot frame, meters, +X forward, +Y left
   * @return the shooter's field-relative velocity; {@code omegaRadiansPerSecond} equals chassis
   *     omega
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
   * Returns how fast a turret's robot-relative angle must change (rad/s, CCW positive) to stay
   * pointed at {@code aimPoint} while driving and spinning. Feed this into the turret motor's
   * velocity feedforward so the turret tracks smoothly without lagging behind strafing or rotation.
   *
   * @param shooterLocation field-relative shooter (turret pivot) location, in meters
   * @param shooterVelocity the shooter's field-relative velocity, from {@link #getShooterVelocity}
   * @param aimPoint the field point being aimed at, usually the virtual target
   * @return the required rate of the turret's robot-relative angle, in radians per second
   */
  public static double getTurretAimRate(
      Translation2d shooterLocation, ChassisSpeeds shooterVelocity, Translation2d aimPoint) {
    return getFieldAimRate(shooterLocation, shooterVelocity, aimPoint)
        - shooterVelocity.omegaRadiansPerSecond;
  }

  /**
   * Returns how fast the field bearing from {@code shooterLocation} to {@code aimPoint} is changing
   * (rad/s, CCW positive). Pass this as the velocity feedforward to {@code
   * SwerveChassis.aimAt(...)} when aiming with the whole chassis while strafing past a target.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity the shooter's field-relative velocity, from {@link #getShooterVelocity}
   * @param aimPoint the field point being aimed at, usually the virtual target
   * @return the rate of the field bearing to {@code aimPoint}, in radians per second
   */
  public static double getFieldAimRate(
      Translation2d shooterLocation, ChassisSpeeds shooterVelocity, Translation2d aimPoint) {
    return getFieldAimRate(shooterLocation, shooterVelocity, aimPoint, 0.0);
  }

  /**
   * Returns how fast the field bearing from {@code shooterLocation} to {@code aimPoint} is changing
   * (rad/s, CCW positive), clamping the denominator distance to at least {@code minRangeMeters}.
   * Use this overload when the robot may drive very close to the aim point so the feedforward rate
   * does not spike at near-zero range.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity the shooter's field-relative velocity
   * @param aimPoint the field point being aimed at
   * @param minRangeMeters minimum effective distance floor in meters to prevent singularity spikes
   * @return the rate of the field bearing to {@code aimPoint}, in radians per second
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
    return (dy * shooterVelocity.vxMetersPerSecond - dx * shooterVelocity.vyMetersPerSecond)
        / effR2;
  }

  /**
   * Returns the angular acceleration (rad/s^2, CCW positive) of the field bearing from {@code
   * shooterLocation} to {@code aimPoint}. Use this as second-order phase-lead feedforward for
   * high-speed target tracking (for example, inside {@code SwerveChassis.calculateHeadingOmega}).
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity the shooter's field-relative velocity
   * @param fieldRelativeAccel field-relative linear acceleration (nullable to use Coriolis only)
   * @param aimPoint the field point being aimed at
   * @return angular acceleration of the bearing to {@code aimPoint}, in rad/s^2
   */
  public static double getFieldAimAccel(
      Translation2d shooterLocation,
      ChassisSpeeds shooterVelocity,
      ChassisAccels fieldRelativeAccel,
      Translation2d aimPoint) {
    return getFieldAimAccel(shooterLocation, shooterVelocity, fieldRelativeAccel, aimPoint, 0.0);
  }

  /**
   * Returns the angular acceleration (rad/s^2, CCW positive) of the field bearing from {@code
   * shooterLocation} to {@code aimPoint}, clamping the denominator distance to at least {@code
   * minRangeMeters}. Use this when driving close to the target so second-order aim feedforward
   * stays well-behaved.
   *
   * @param shooterLocation field-relative shooter location, in meters
   * @param shooterVelocity the shooter's field-relative velocity
   * @param fieldRelativeAccel field-relative linear acceleration (nullable to use Coriolis only)
   * @param aimPoint the field point being aimed at
   * @param minRangeMeters minimum effective distance floor in meters to prevent singularity spikes
   * @return angular acceleration of the bearing to {@code aimPoint}, in rad/s^2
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
