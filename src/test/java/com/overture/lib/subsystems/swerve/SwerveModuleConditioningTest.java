// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.SwerveModule.ConditionedCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.junit.jupiter.api.Test;

/** Pure in-process tests for {@link SwerveModule#conditionCommand} actuator conditioning. */
class SwerveModuleConditioningTest {
  @Test
  void optimizesAngleFlipsFeedforwardSignAndAppliesCosCubedScaling() {
    // Module currently facing 0 deg; target asks for +2.0 m/s at 150 deg.
    // Optimize flips it to -30 deg (-2.0 m/s), cos(30 deg)^3 = (sqrt(3)/2)^3 ~= 0.6495.
    ModuleCommand cmd =
        new ModuleCommand(
            new SwerveModuleState(2.0, Rotation2d.fromDegrees(150.0)), 0.5, 4.0, 40.0, 2.0);
    SwerveModuleState measured = new SwerveModuleState(0.5, Rotation2d.kZero);

    ConditionedCommand out = SwerveModule.conditionCommand(cmd, measured, 0.5, false);

    double expectedScale = Math.pow(Math.cos(Math.toRadians(30.0)), 3);
    assertEquals(-30.0, out.targetState().angle.getDegrees(), 1e-6);
    assertEquals(-2.0 * expectedScale, out.targetState().speedMetersPerSecond, 1e-6);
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
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0.2)), 0.0, 0.0, 0.0, 0.0);
    SwerveModuleState measured = new SwerveModuleState(0.0, Rotation2d.kZero);

    ConditionedCommand normal = SwerveModule.conditionCommand(restCmd, measured, 0.5, false);
    assertTrue(normal.holdTurnZeroVolts());
    assertTrue(normal.idleDriveAtRest());

    // X-mode (forceAngle=true) keeps active azimuth position control even inside deadband.
    ConditionedCommand xMode = SwerveModule.conditionCommand(restCmd, measured, 0.5, true);
    assertFalse(xMode.holdTurnZeroVolts());
    assertTrue(xMode.idleDriveAtRest());
  }
}
