// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

/** Checks the interpolating table and the shoot-on-the-move solver. */
class TargetingWhileMovingTest {
  private static final double kEpsilon = 1e-9;

  private static InterpolatingTable travelTime() {
    // Distance (m) -> projectile travel time (s).
    return new InterpolatingTable(0.0, 0.0, 10.0, 1.0);
  }

  @Test
  void interpolatingTableInterpolatesLinearly() {
    InterpolatingTable table = travelTime();
    assertEquals(0.0, table.get(0.0), kEpsilon);
    assertEquals(0.5, table.get(5.0), kEpsilon);
    assertEquals(1.0, table.get(10.0), kEpsilon);
  }

  @Test
  void interpolatingTableClampsOutsideItsRange() {
    InterpolatingTable table = travelTime();
    assertEquals(0.0, table.get(-5.0), kEpsilon);
    assertEquals(1.0, table.get(50.0), kEpsilon);
  }

  @Test
  void varargsConstructorRejectsOddArgumentCounts() {
    try {
      new InterpolatingTable(1.0, 2.0, 3.0);
      throw new AssertionError("expected an IllegalArgumentException");
    } catch (IllegalArgumentException expected) {
      // expected
    }
  }

  @Test
  void stationaryRobotAimsAtTheRealTarget() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));

    Translation2d aim =
        targeting.getMovingTarget(
            new Pose2d(0, 0, Rotation2d.kZero), new ChassisSpeeds(0, 0, 0), new ChassisAccels());

    // With no chassis motion the virtual goal collapses onto the real one.
    assertEquals(10.0, aim.getX(), 1e-6);
    assertEquals(0.0, aim.getY(), 1e-6);
  }

  @Test
  void movingTowardTheTargetPullsTheAimPointBack() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));

    // Driving at the target in +X: the virtual goal shifts toward us (smaller X),
    // because the projectile inherits our forward velocity.
    Translation2d aim =
        targeting.getMovingTarget(
            new Pose2d(0, 0, Rotation2d.kZero), new ChassisSpeeds(2.0, 0, 0), new ChassisAccels());

    assertTrue(aim.getX() < 10.0, "expected the aim point to lead backwards, got " + aim.getX());
    assertEquals(0.0, aim.getY(), 1e-6);
  }

  /**
   * Pins the fixed point refinement itself, not just its direction.
   *
   * <p>With t(d) = d/10, a target 10 m ahead and 2 m/s of closing speed, a single unrefined pass
   * gives 10 - 1.0*2 = 8.0. The loop then walks 8.0 -> 8.4 -> 8.32 and stops on the 0.010 s
   * tolerance. Asserting the exact converged value is what makes this test fail if the loop is
   * removed, its bound changed, or the tolerance altered - the weaker inequality above passes for
   * every one of those mutations.
   */
  @Test
  void refinementConvergesToItsFixedPoint() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));

    Translation2d aim =
        targeting.getMovingTarget(
            new Pose2d(0, 0, Rotation2d.kZero), new ChassisSpeeds(2.0, 0, 0), new ChassisAccels());

    assertEquals(8.32, aim.getX(), 1e-9, "refinement should converge to 8.32, got " + aim.getX());
  }

  @Test
  void lateralMotionShiftsTheAimPointSideways() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));

    Translation2d aim =
        targeting.getMovingTarget(
            new Pose2d(0, 0, Rotation2d.kZero), new ChassisSpeeds(0, 2.0, 0), new ChassisAccels());

    // Strafing +Y means aiming toward -Y to compensate.
    assertTrue(aim.getY() < 0.0, "expected a negative Y offset, got " + aim.getY());
  }

  @Test
  void accelerationCompensationShiftsTheAimPoint() {
    TargetingWhileMoving noAccelComp = new TargetingWhileMoving(travelTime(), 0.0);
    TargetingWhileMoving withAccelComp = new TargetingWhileMoving(travelTime(), 0.5);

    noAccelComp.setTargetLocation(new Translation2d(10, 0));
    withAccelComp.setTargetLocation(new Translation2d(10, 0));

    Pose2d pose = new Pose2d(0, 0, Rotation2d.kZero);
    ChassisSpeeds speeds = new ChassisSpeeds(1.0, 0, 0);
    ChassisAccels accels = new ChassisAccels(4.0, 0, 0);

    double without = noAccelComp.getMovingTarget(pose, speeds, accels).getX();
    double with = withAccelComp.getMovingTarget(pose, speeds, accels).getX();

    assertTrue(with < without, "accel compensation should pull the aim point further back");
  }

  // ---- Offset shooter (turret) ----

  /** With the shooter at the robot center, the offset overload must match the original exactly. */
  @Test
  void shooterAtRobotCenterMatchesTheOriginal() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));
    Pose2d pose = new Pose2d(0, 0, Rotation2d.kZero);
    ChassisSpeeds speeds = new ChassisSpeeds(2.0, 0, 3.0);

    Translation2d original = targeting.getMovingTarget(pose, speeds, new ChassisAccels());
    Translation2d centered =
        targeting.getMovingTarget(pose, speeds, new ChassisAccels(), Translation2d.kZero);

    assertEquals(original.getX(), centered.getX(), kEpsilon);
    assertEquals(original.getY(), centered.getY(), kEpsilon);
  }

  /**
   * Time of flight must be looked up from the shooter, not the robot center.
   *
   * <p>Shooter 2 m ahead of center, target 10 m ahead, 2 m/s closing: the loop starts from 8 m (t =
   * 0.8) and walks 8.4 -> 8.72 -> 8.656, stopping on the 0.010 s tolerance. Measured from the robot
   * center instead it would converge to 8.32.
   */
  @Test
  void timeOfFlightIsMeasuredFromTheShooter() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));

    Translation2d aim =
        targeting.getMovingTarget(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(2.0, 0, 0),
            new ChassisAccels(),
            new Translation2d(2.0, 0));

    assertEquals(8.656, aim.getX(), 1e-9, "should converge from the shooter, got " + aim.getX());
    assertEquals(0.0, aim.getY(), 1e-9);
  }

  @Test
  void shooterLocationRotatesWithTheRobot() {
    // Shooter 0.5 m ahead of center, robot facing +Y: the shooter is 0.5 m along +Y.
    Translation2d shooter =
        TargetingWhileMoving.getShooterLocation(
            new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90)), new Translation2d(0.5, 0));

    assertEquals(1.0, shooter.getX(), 1e-12);
    assertEquals(2.5, shooter.getY(), 1e-12);
  }

  /** Spinning in place moves an offset shooter sideways at omega * |r|. */
  @Test
  void spinningMovesAnOffsetShooter() {
    // Shooter 0.5 m to the left, spinning CCW at 2 rad/s: it moves backwards (-X) at 1 m/s.
    ChassisSpeeds facingX =
        TargetingWhileMoving.getShooterVelocity(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(0, 0, 2.0),
            new Translation2d(0, 0.5));
    assertEquals(-1.0, facingX.vxMetersPerSecond, 1e-12);
    assertEquals(0.0, facingX.vyMetersPerSecond, 1e-12);
    assertEquals(2.0, facingX.omegaRadiansPerSecond, 1e-12);

    // Same physical spot (0.5 m ahead while facing +Y), so the same field velocity.
    ChassisSpeeds facingY =
        TargetingWhileMoving.getShooterVelocity(
            new Pose2d(0, 0, Rotation2d.fromDegrees(90)),
            new ChassisSpeeds(0, 0, 2.0),
            new Translation2d(0.5, 0));
    assertEquals(-1.0, facingY.vxMetersPerSecond, 1e-12);
    assertEquals(0.0, facingY.vyMetersPerSecond, 1e-12);

    // Chassis translation adds on top.
    ChassisSpeeds moving =
        TargetingWhileMoving.getShooterVelocity(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(1.5, -0.5, 2.0),
            new Translation2d(0, 0.5));
    assertEquals(0.5, moving.vxMetersPerSecond, 1e-12);
    assertEquals(-0.5, moving.vyMetersPerSecond, 1e-12);
  }

  /**
   * Spinning in place with an offset shooter must move the aim point; measured from the robot
   * center the spin is invisible and the aim stays on the real target.
   */
  @Test
  void spinningInPlaceShiftsTheAimPointForAnOffsetShooter() {
    TargetingWhileMoving targeting = new TargetingWhileMoving(travelTime());
    targeting.setTargetLocation(new Translation2d(10, 0));
    Pose2d pose = new Pose2d(0, 0, Rotation2d.kZero);
    ChassisSpeeds spinning = new ChassisSpeeds(0, 0, 2.0);
    Translation2d robotToShooter = new Translation2d(0, 0.5);

    Translation2d fromCenter = targeting.getMovingTarget(pose, spinning, new ChassisAccels());
    Translation2d fromShooter =
        targeting.getMovingTarget(pose, spinning, new ChassisAccels(), robotToShooter);

    assertEquals(10.0, fromCenter.getX(), 1e-9);
    // The shooter moves -X at 1 m/s, so the virtual goal shifts +X to compensate.
    assertTrue(fromShooter.getX() > 10.0, "expected +X shift, got " + fromShooter.getX());

    // And it is exactly the original solve run from the shooter with the shooter's velocity.
    Translation2d shooterLocation = TargetingWhileMoving.getShooterLocation(pose, robotToShooter);
    ChassisSpeeds shooterVelocity =
        TargetingWhileMoving.getShooterVelocity(pose, spinning, robotToShooter);
    Translation2d expected =
        targeting.getMovingTarget(
            new Pose2d(shooterLocation, Rotation2d.kZero), shooterVelocity, new ChassisAccels());
    assertEquals(expected.getX(), fromShooter.getX(), kEpsilon);
    assertEquals(expected.getY(), fromShooter.getY(), kEpsilon);
  }

  // ---- Aim rate feedforward ----

  @Test
  void turretAimRateIsMinusOmegaWhenOnlySpinning() {
    double rate =
        TargetingWhileMoving.getTurretAimRate(
            Translation2d.kZero, new ChassisSpeeds(0, 0, 2.0), new Translation2d(5, 0));
    assertEquals(-2.0, rate, 1e-12);
  }

  @Test
  void aimRateWhileDrivingPastTheTarget() {
    // Driving +X at 2 m/s with the target 5 m to the left: the target falls behind, so the turret
    // has to turn CCW at v / d = 0.4 rad/s, and the chassis heading would too.
    ChassisSpeeds driving = new ChassisSpeeds(2.0, 0, 0);
    Translation2d target = new Translation2d(0, 5);

    assertEquals(
        0.4, TargetingWhileMoving.getTurretAimRate(Translation2d.kZero, driving, target), 1e-12);
    assertEquals(
        0.4, TargetingWhileMoving.getFieldAimRate(Translation2d.kZero, driving, target), 1e-12);
  }

  /** Field aim rate is the turret rate with the chassis rotation added back. */
  @Test
  void fieldAimRateIsTurretAimRatePlusOmega() {
    ChassisSpeeds velocity = new ChassisSpeeds(1.2, -0.7, 1.5);
    Translation2d shooter = new Translation2d(3, 4);
    Translation2d target = new Translation2d(8, 1);

    double turret = TargetingWhileMoving.getTurretAimRate(shooter, velocity, target);
    double field = TargetingWhileMoving.getFieldAimRate(shooter, velocity, target);
    assertEquals(field - 1.5, turret, 1e-12);
  }

  /** The aim rate is an analytic derivative; check it against a finite difference. */
  @Test
  void aimRateMatchesAFiniteDifference() {
    Pose2d pose = new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(30));
    ChassisSpeeds velocity = new ChassisSpeeds(1.1, -0.6, 1.7);
    Translation2d robotToShooter = new Translation2d(-0.1, 0.13);
    Translation2d target = new Translation2d(7.0, 4.0);
    double dt = 1e-6;

    Pose2d later =
        new Pose2d(
            pose.getX() + velocity.vxMetersPerSecond * dt,
            pose.getY() + velocity.vyMetersPerSecond * dt,
            Rotation2d.fromRadians(
                pose.getRotation().getRadians() + velocity.omegaRadiansPerSecond * dt));

    double numeric =
        (turretAngle(later, robotToShooter, target) - turretAngle(pose, robotToShooter, target))
            / dt;
    double analytic =
        TargetingWhileMoving.getTurretAimRate(
            TargetingWhileMoving.getShooterLocation(pose, robotToShooter),
            TargetingWhileMoving.getShooterVelocity(pose, velocity, robotToShooter),
            target);

    assertEquals(numeric, analytic, 1e-5);
  }

  /** Field aim angular acceleration matches finite difference of field aim rate. */
  @Test
  void fieldAimAccelMatchesAFiniteDifference() {
    Translation2d pos0 = new Translation2d(2.0, 1.5);
    ChassisSpeeds vel0 = new ChassisSpeeds(2.4, -1.3, 0.0);
    ChassisAccels acc = new ChassisAccels(-1.8, 2.6, 0.0);
    Translation2d target = new Translation2d(6.5, 4.2);
    double dt = 1e-6;

    Translation2d pos1 =
        new Translation2d(
            pos0.getX() + vel0.vxMetersPerSecond * dt, pos0.getY() + vel0.vyMetersPerSecond * dt);
    ChassisSpeeds vel1 =
        new ChassisSpeeds(
            vel0.vxMetersPerSecond + acc.axMetersPerSecondSquared * dt,
            vel0.vyMetersPerSecond + acc.ayMetersPerSecondSquared * dt,
            0.0);

    double rate0 = TargetingWhileMoving.getFieldAimRate(pos0, vel0, target);
    double rate1 = TargetingWhileMoving.getFieldAimRate(pos1, vel1, target);
    double numericAccel = (rate1 - rate0) / dt;
    double analyticAccel = TargetingWhileMoving.getFieldAimAccel(pos0, vel0, acc, target);

    assertEquals(numericAccel, analyticAccel, 1e-5);
  }

  /** Robot relative angle from the shooter to a field point, radians. */
  private static double turretAngle(
      Pose2d pose, Translation2d robotToShooter, Translation2d target) {
    Translation2d shooter = TargetingWhileMoving.getShooterLocation(pose, robotToShooter);
    return Math.atan2(target.getY() - shooter.getY(), target.getX() - shooter.getX())
        - pose.getRotation().getRadians();
  }
}
