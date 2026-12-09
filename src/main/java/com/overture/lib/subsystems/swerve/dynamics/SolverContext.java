// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.geometry.Translation3d;

/**
 * Package-private per-tick physical constraint context shared across {@link
 * SwerveSetpointGenerator} solvers and {@link SetpointBuilder}.
 *
 * @param dt sanitized loop period, in seconds
 * @param com live 3D center of mass, in meters
 * @param mu active tire-carpet friction coefficient
 * @param battV live battery voltage, in volts
 * @param statorForceLimit single-wheel stator force ceiling, in Newtons
 * @param maxPhysicalLinearAccel linear acceleration limit from friction and anti-tip, in m/s^2
 * @param supplyCurrentBudgetA total drivetrain supply-current allowance, in amps
 * @param perWheelGripScale optional per-wheel TCS trims in {@code (0, 1]} (nullable)
 * @param env precomputed per-wheel velocity directions and forward back-EMF limits
 */
record SolverContext(
    double dt,
    Translation3d com,
    double mu,
    double battV,
    double statorForceLimit,
    double maxPhysicalLinearAccel,
    double supplyCurrentBudgetA,
    double[] perWheelGripScale,
    WheelEnvelope env) {}
