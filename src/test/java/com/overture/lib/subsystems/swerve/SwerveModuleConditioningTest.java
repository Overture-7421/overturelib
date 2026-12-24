// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.SwerveModule.ConditionedCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** Pure in-process tests for {@link SwerveModule#conditionCommand} actuator conditioning. */
class SwerveModuleConditioningTest {
  @Test
  void optimizesAngleFlipsFeedforwardSignAndAppliesCosCubedScaling() {
    ModuleCommand cmd =
        new ModuleCommand(
            new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(150.0)), 0.5, 4.0, 40.0, 2.0);
    SwerveModuleVelocity measured = new SwerveModuleVelocity(0.5, Rotation2d.ZERO);

    ConditionedCommand out = SwerveModule.conditionCommand(cmd, measured, 0.5, false);

    double expectedScale = Math.pow(Math.cos(Math.toRadians(30.0)), 3);
    assertEquals(-30.0, out.targetState().angle.getDegrees(), 1e-6);
    assertEquals(-2.0 * expectedScale, out.targetState().velocity, 1e-6);
    assertEquals(-40.0 * expectedScale, out.effectiveFeedforwardAmps(), 1e-6);
    assertEquals(-2.0 * expectedScale, out.effectiveFeedforwardVolts(), 1e-6);
    assertEquals(-4.0 * expectedScale, out.effectiveFeedforwardAccelMps2(), 1e-6);
    assertFalse(out.idleDriveAtRest());
    assertFalse(out.holdTurnZeroVolts());
  }

  @Test
  void holdsZeroVoltsInsideTurnDeadbandUnlessForceAngleIsSet() {
    ModuleCommand restCmd =
        new ModuleCommand(
            new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.0, 0.0);
    SwerveModuleVelocity measured = new SwerveModuleVelocity(0.0, Rotation2d.ZERO);

    ConditionedCommand normal = SwerveModule.conditionCommand(restCmd, measured, 0.5, false);
    assertTrue(normal.holdTurnZeroVolts());
    assertTrue(normal.idleDriveAtRest());

    ConditionedCommand xMode = SwerveModule.conditionCommand(restCmd, measured, 0.5, true);
    assertFalse(xMode.holdTurnZeroVolts());
    assertTrue(xMode.idleDriveAtRest());
  }

  @Test
  void antiCommutatorLeadPrevents180DegFlipWhenSpinningPast90Deg() {
    // Desired wheel direction is 0 deg; wheel overshot to +95 deg while spinning fast at +3.0 rps
    // (~18.8 rad/s). Without spin-opposing lead, optimize() flips to +180 deg (ahead of spin),
    // accelerating the module into a runaway helicopter spin. With lead, it stays on 0 deg so the
    // steer controller brakes against the spin.
    ModuleCommand cmd =
        new ModuleCommand(new SwerveModuleVelocity(3.0, Rotation2d.ZERO), 0, 0, 0, 0);
    SwerveModuleVelocity spinningPast90 =
        new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(95.0));

    ConditionedCommand out = SwerveModule.conditionCommand(cmd, spinningPast90, 3.0, 0.5, false);

    assertEquals(0.0, out.targetState().angle.getDegrees(), 1e-6);
    assertEquals(0.0, out.targetState().velocity, 1e-6);

    // At rest (0 rps), standard shortest-path optimization still flips to 180 deg.
    ConditionedCommand atRest = SwerveModule.conditionCommand(cmd, spinningPast90, 0.0, 0.5, false);
    assertEquals(180.0, Math.abs(atRest.targetState().angle.getDegrees()), 1e-6);

    // Approaching a target pole normally at moderate speed (-0.8 rps, err=-83 deg) does NOT flip.
    ModuleCommand approachCmd =
        new ModuleCommand(new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(-41.8)), 0, 0, 0, 0);
    SwerveModuleVelocity approaching = new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(41.7));
    ConditionedCommand approachOut =
        SwerveModule.conditionCommand(approachCmd, approaching, -0.8, 0.5, false);
    assertEquals(-41.8, approachOut.targetState().angle.getDegrees(), 1e-6);
  }
}
