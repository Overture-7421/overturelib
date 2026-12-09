// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Pure stateless kinematics and Proximate Time-Optimal Servo (PTOS) profile math for point-to-point
 * holonomic pose control ({@link DriveToPoseCommand}).
 *
 * <p>All linear quantities are in meters, m/s, and m/s^2 in the WPILib field frame; all angles are
 * in radians (CCW positive).
 */
public final class PoseProfileMath {
  private static final double kMinDistanceMeters = 1e-6;

  /**
   * Line-of-sight pose error from current pose to target pose in field coordinates.
   *
   * @param dxMeters X error ({@code target.x - current.x}), in meters
   * @param dyMeters Y error ({@code target.y - current.y}), in meters
   * @param distanceMeters Euclidean translation error norm, in meters
   * @param headingErrorRadians wrapped angular error ({@code target - current}) in {@code [-pi,
   *     pi]}
   */
  public record PoseError(
      double dxMeters, double dyMeters, double distanceMeters, double headingErrorRadians) {}

  /**
   * Resolved field-relative planar velocity components.
   *
   * @param vxMps field-relative X velocity, in m/s
   * @param vyMps field-relative Y velocity, in m/s
   */
  public record FieldVelocity(double vxMps, double vyMps) {}

  /** Utility class; not instantiable. */
  private PoseProfileMath() {}

  /**
   * Computes the field-frame translation and wrapped heading error from {@code currentPose} to
   * {@code targetPose}. Use this to drive line-of-sight braking profiles and goal tolerance checks.
   *
   * @param currentPose current field-relative robot pose
   * @param targetPose desired field-relative target pose
   * @return line-of-sight displacement, distance norm, and wrapped heading error
   */
  public static PoseError computeError(Pose2d currentPose, Pose2d targetPose) {
    double dx = targetPose.getX() - currentPose.getX();
    double dy = targetPose.getY() - currentPose.getY();
    double dist = Math.hypot(dx, dy);
    double headingErr =
        MathUtil.angleModulus(
            targetPose.getRotation().minus(currentPose.getRotation()).getRadians());
    return new PoseError(dx, dy, dist, headingErr);
  }

  /**
   * Computes the C1-continuous PTOS target approach speed (m/s) for a remaining distance {@code
   * distanceMeters}. Uses a critically-damped linear core inside {@code eL = maxDecel / kP^2} and a
   * square-root braking curve outside so the robot converges quickly without overshoot.
   *
   * @param distanceMeters remaining Euclidean distance to the target, in meters
   * @param maxVelocityMps upper speed cap, in m/s
   * @param maxDecelMps2 braking deceleration limit, in m/s^2
   * @param linearKp small-error proportional gain, in {@code (m/s)/m}
   * @param deadbandMeters distance below which approach speed drops to zero, in meters
   * @return non-negative desired approach speed toward the target, in m/s
   */
  public static double ptosApproachSpeedMps(
      double distanceMeters,
      double maxVelocityMps,
      double maxDecelMps2,
      double linearKp,
      double deadbandMeters) {
    if (!Double.isFinite(distanceMeters) || distanceMeters <= Math.max(0.0, deadbandMeters)) {
      return 0.0;
    }
    double cap = Math.max(0.0, maxVelocityMps);
    double kp = Math.max(0.1, linearKp);
    double decel = Math.max(0.1, maxDecelMps2);
    double eLinear = decel / (kp * kp);
    double rawSpeed =
        distanceMeters <= eLinear
            ? kp * distanceMeters
            : Math.sqrt(2.0 * decel * (distanceMeters - 0.5 * eLinear));
    return MathUtil.clamp(rawSpeed, 0.0, cap);
  }

  /**
   * Advances the scalar approach speed toward {@code targetSpeedMps} while respecting the upward
   * acceleration ceiling {@code maxAccelMps2} and anchoring to {@code measuredClosingSpeedMps} so
   * the profile never winds up when blocked or aligning wheels. Downward steps follow the braking
   * curve directly so closing targets never lag into overshoot.
   *
   * @param currentProfileSpeedMps previous scalar profile speed, in m/s
   * @param measuredClosingSpeedMps actual chassis closing speed along the line of sight, in m/s
   * @param targetSpeedMps desired PTOS approach speed for this tick, in m/s
   * @param maxAccelMps2 maximum upward acceleration rate, in m/s^2
   * @param dtSeconds elapsed loop period, in seconds
   * @return updated scalar approach speed, in m/s
   */
  public static double stepApproachSpeed(
      double currentProfileSpeedMps,
      double measuredClosingSpeedMps,
      double targetSpeedMps,
      double maxAccelMps2,
      double dtSeconds) {
    double prev =
        Double.isFinite(currentProfileSpeedMps) ? Math.max(0.0, currentProfileSpeedMps) : 0.0;
    double meas =
        Double.isFinite(measuredClosingSpeedMps) ? Math.max(0.0, measuredClosingSpeedMps) : 0.0;
    double target = Double.isFinite(targetSpeedMps) ? Math.max(0.0, targetSpeedMps) : 0.0;
    if (target <= prev) {
      return target;
    }
    double step = Math.max(0.1, maxAccelMps2) * MathUtil.clamp(dtSeconds, 1e-4, 0.25);
    double ceiling = Math.max(prev, meas + step);
    return Math.min(target, Math.min(prev + step, ceiling));
  }

  /**
   * Projects the robot's current field-relative velocity onto the unit line-of-sight vector toward
   * the target, clamped to non-negative values. Use this on command initialization to seed the
   * profile speed smoothly from an ongoing teleop or path motion.
   *
   * @param error line-of-sight pose error
   * @param fieldVxMps current field-relative X velocity, in m/s
   * @param fieldVyMps current field-relative Y velocity, in m/s
   * @return non-negative closing speed along the line of sight, in m/s
   */
  public static double closingSpeedMps(PoseError error, double fieldVxMps, double fieldVyMps) {
    if (error.distanceMeters() <= kMinDistanceMeters) {
      return 0.0;
    }
    double ux = error.dxMeters() / error.distanceMeters();
    double uy = error.dyMeters() / error.distanceMeters();
    double proj = fieldVxMps * ux + fieldVyMps * uy;
    return Double.isFinite(proj) ? Math.max(0.0, proj) : 0.0;
  }

  /**
   * Computes a smooth 0-to-1 feedforward scale factor based on remaining distance to the target
   * (inspired by 6328's {@code DriveToPose}). Returns {@code 0.0} inside {@code ffMinRadiusMeters}
   * and {@code 1.0} beyond {@code ffMaxRadiusMeters} so near-target final alignment is not fought
   * by coarse feedforward velocity.
   *
   * @param distanceMeters Euclidean distance to target, in meters
   * @param ffMinRadiusMeters inner radius where feedforward reaches zero, in meters
   * @param ffMaxRadiusMeters outer radius where feedforward reaches full strength, in meters
   * @return feedforward scale factor in {@code [0.0, 1.0]}
   */
  public static double ffScale(
      double distanceMeters, double ffMinRadiusMeters, double ffMaxRadiusMeters) {
    if (!Double.isFinite(distanceMeters) || distanceMeters <= ffMinRadiusMeters) {
      return 0.0;
    }
    double span = ffMaxRadiusMeters - ffMinRadiusMeters;
    if (span <= kMinDistanceMeters) {
      return 1.0;
    }
    return MathUtil.clamp((distanceMeters - ffMinRadiusMeters) / span, 0.0, 1.0);
  }

  /**
   * Resolves the total field-relative planar velocity command by combining the line-of-sight
   * approach vector with scaled target velocity feedforward, capped to {@code maxVelocityMps}.
   *
   * @param error line-of-sight pose error
   * @param approachSpeedMps scalar approach speed along the line of sight, in m/s
   * @param ffVxMps target field-relative X velocity feedforward, in m/s
   * @param ffVyMps target field-relative Y velocity feedforward, in m/s
   * @param ffScaleFactor feedforward blend scalar in {@code [0.0, 1.0]}
   * @param maxVelocityMps upper resultant speed cap, in m/s
   * @return capped field-relative planar velocity command
   */
  public static FieldVelocity resolveFieldVelocity(
      PoseError error,
      double approachSpeedMps,
      double ffVxMps,
      double ffVyMps,
      double ffScaleFactor,
      double maxVelocityMps) {
    double vx = 0.0;
    double vy = 0.0;
    if (error.distanceMeters() > kMinDistanceMeters && approachSpeedMps > 0.0) {
      double scale = approachSpeedMps / error.distanceMeters();
      vx = error.dxMeters() * scale;
      vy = error.dyMeters() * scale;
    }
    double cleanScale = MathUtil.clamp(ffScaleFactor, 0.0, 1.0);
    if (Double.isFinite(ffVxMps) && Double.isFinite(ffVyMps)) {
      vx += cleanScale * ffVxMps;
      vy += cleanScale * ffVyMps;
    }
    double norm = Math.hypot(vx, vy);
    double cap = Math.max(0.0, maxVelocityMps);
    if (norm > cap && norm > kMinDistanceMeters) {
      double shrink = cap / norm;
      vx *= shrink;
      vy *= shrink;
    }
    return new FieldVelocity(vx, vy);
  }

  /**
   * Checks whether {@code currentPose} lies within both translation and heading tolerances of
   * {@code targetPose}. Use this for superstructure readiness triggers or command exit predicates.
   *
   * @param currentPose current field-relative robot pose
   * @param targetPose desired field-relative target pose
   * @param positionToleranceMeters maximum allowed Euclidean translation error, in meters
   * @param headingToleranceRadians maximum allowed absolute wrapped heading error, in radians
   * @return {@code true} when both position and heading errors are within tolerance
   */
  public static boolean withinTolerance(
      Pose2d currentPose,
      Pose2d targetPose,
      double positionToleranceMeters,
      double headingToleranceRadians) {
    PoseError error = computeError(currentPose, targetPose);
    return error.distanceMeters() <= Math.max(0.0, positionToleranceMeters)
        && Math.abs(error.headingErrorRadians()) <= Math.max(0.0, headingToleranceRadians);
  }

  /**
   * Computes a conservative default translation acceleration limit (m/s^2) from carpet grip and
   * anti-tip geometry.
   *
   * @param defaultCoF nominal tire-carpet coefficient of friction {@code mu}
   * @param gravityMps2 gravitational acceleration, in m/s^2
   * @param comHeightMeters center-of-mass height above the floor, in meters
   * @param minSupportMarginMeters smallest horizontal distance from COM to the wheelbase polygon,
   *     in meters
   * @return default translation acceleration limit, in m/s^2
   */
  public static double defaultMaxAccelMps2(
      double defaultCoF,
      double gravityMps2,
      double comHeightMeters,
      double minSupportMarginMeters) {
    double gripAccel = MathUtil.clamp(defaultCoF, 0.35, 1.50) * gravityMps2;
    if (comHeightMeters > 1e-3 && minSupportMarginMeters > 1e-3) {
      double antiTip = gravityMps2 * (minSupportMarginMeters / comHeightMeters) * 0.85;
      gripAccel = Math.min(gripAccel, antiTip);
    }
    return MathUtil.clamp(0.60 * gripAccel, 1.5, 8.0);
  }

  /**
   * Rotates a robot-relative planar velocity into the field frame using {@code robotHeading}.
   *
   * @param robotVxMps robot-frame X velocity (+X forward), in m/s
   * @param robotVyMps robot-frame Y velocity (+Y left), in m/s
   * @param robotHeading current field-relative heading
   * @return field-relative planar velocity
   */
  public static FieldVelocity robotToFieldVelocity(
      double robotVxMps, double robotVyMps, Rotation2d robotHeading) {
    Translation2d field = new Translation2d(robotVxMps, robotVyMps).rotateBy(robotHeading);
    return new FieldVelocity(field.getX(), field.getY());
  }
}
