// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class ShotSolverTest {

  @Test
  void matchesAnalyticConstantSpeedInterceptSolution() {
    // Constant horizontal projectile speed v_p = 10 m/s -> tof(d) = d / 10.
    InterpolatingTable tofTable = new InterpolatingTable(0.0, 0.0, 20.0, 2.0);
    ShotSolver solver = new ShotSolver(tofTable);

    // Shooter at (0, 0), target at (6, 0), robot strafing +Y at 3 m/s.
    // Exact intercept: |T - v*t| = v_p * t  =>  36 + 9*t^2 = 100*t^2  =>  t = 6 / sqrt(91).
    double expectedTof = 6.0 / Math.sqrt(91.0);
    ShotSolution sol =
        solver.solve(
            new Pose2d(0.0, 0.0, Rotation2d.kZero),
            new ChassisSpeeds(0.0, 3.0, 0.0),
            new ChassisAccels(),
            new Translation2d(6.0, 0.0));

    assertTrue(sol.valid());
    assertEquals(expectedTof, sol.timeOfFlightSeconds(), 1e-4);
    assertEquals(6.0, sol.virtualTargetMeters().getX(), 1e-3);
    assertEquals(-3.0 * expectedTof, sol.virtualTargetMeters().getY(), 1e-3);
    assertEquals(10.0 * expectedTof, sol.virtualDistanceMeters(), 1e-3);

    // Zero heading error => zero predicted miss.
    assertEquals(0.0, sol.predictedMissMeters(sol.aimHeading()), 1e-9);
    assertTrue(sol.isWithinMissRadius(sol.aimHeading(), 0.05));

    // 5 deg off at ~6.29 m range => chord miss ~= 2 * 6.29 * sin(2.5 deg) ~= 0.549 m.
    Rotation2d offBy5Deg = sol.aimHeading().plus(Rotation2d.fromDegrees(5.0));
    double expectedMiss = 2.0 * sol.virtualDistanceMeters() * Math.sin(Math.toRadians(2.5));
    assertEquals(expectedMiss, sol.predictedMissMeters(offBy5Deg), 1e-4);
    assertFalse(sol.isWithinMissRadius(offBy5Deg, 0.25));
  }

  @Test
  void appliesRearShooterOffsetFaceRotationAndLatencyLookahead() {
    InterpolatingTable tofTable = new InterpolatingTable(0.0, 0.0, 10.0, 1.0);
    // Rear-mounted shooter at x = -0.30 m facing 180 deg, 0.05 s release latency.
    ShotSolver solver =
        new ShotSolver(tofTable, new Translation2d(-0.30, 0.0), Rotation2d.kPi, 0.05);

    // Robot at (2.0, 0.0) facing 180 deg (rear faces +X toward target at (6.0, 0.0)), driving +X at
    // 2 m/s.
    ShotSolution sol =
        solver.solve(
            new Pose2d(2.0, 0.0, Rotation2d.kPi),
            new ChassisSpeeds(2.0, 0.0, 0.0),
            new ChassisAccels(),
            new Translation2d(6.0, 0.0));

    // Predicted robot X = 2.0 + 2.0*0.05 = 2.10; rear shooter at (-0.30) rotated by 180 deg ->
    // +0.30 => 2.40 m.
    assertEquals(2.40, sol.predictedShooterLocationMeters().getX(), 1e-6);
    assertEquals(3.60, sol.realDistanceMeters(), 1e-6);
    // Bearing from (2.4, 0) to (virtualX, 0) is 0 rad; adding PI face offset yields PI heading.
    assertEquals(180.0, Math.abs(sol.aimHeading().getDegrees()), 1e-6);
    // Moving toward target shortens virtual range relative to static distance.
    assertTrue(sol.virtualDistanceMeters() < sol.realDistanceMeters());
  }
}
