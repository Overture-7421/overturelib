// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import com.overture.lib.subsystems.swerve.ChassisForces;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Pure stateless mapping from robot-relative {@link ChassisForces} (whole-chassis wrench or
 * per-wheel forces) into per-wheel longitudinal rolling forces (Newtons) and non-double-counting
 * feedforward blending.
 */
public final class ChassisForceMath {
  /** Utility class; not instantiable. */
  private ChassisForceMath() {}

  /**
   * Projects {@code forces} onto each module's rolling axis (Newtons). Whole-chassis wrenches are
   * allocated across the four wheels weighted by {@code wheelNormalLoadsN} so heavily loaded
   * corners carry proportionally more force; per-wheel forces are projected directly onto each
   * module's steer angle.
   *
   * @param forces external force feedforward (nullable or zero)
   * @param moduleLocations 4 wheel positions in robot coordinates, in meters
   * @param wheelNormalLoadsN 4 live vertical wheel normal loads, in Newtons
   * @param targetStates 4 resolved module velocity/angle targets
   * @return 4-element array of longitudinal rolling forces in Newtons, or {@code null} when {@code
   *     forces} is null or zero
   */
  public static double[] resolveWheelLongitudinalNewtons(
      ChassisForces forces,
      Translation2d[] moduleLocations,
      double[] wheelNormalLoadsN,
      SwerveModuleState[] targetStates) {
    if (forces == null || forces.isZero()) {
      return null;
    }
    double[] wheelFx = new double[4];
    double[] wheelFy = new double[4];
    if (forces.hasPerWheelForces()) {
      for (int i = 0; i < 4; i++) {
        wheelFx[i] = forces.moduleFxNewtons(i);
        wheelFy[i] = forces.moduleFyNewtons(i);
      }
    } else {
      WheelForceMath.allocateWrenchByWeights(
          moduleLocations,
          wheelNormalLoadsN,
          forces.fxNewtons(),
          forces.fyNewtons(),
          forces.torqueNm(),
          wheelFx,
          wheelFy);
    }

    double[] longitudinal = new double[4];
    for (int i = 0; i < 4; i++) {
      longitudinal[i] =
          WheelForceMath.longitudinalForce(wheelFx[i], wheelFy[i], targetStates[i].angle);
    }
    return longitudinal;
  }

  /**
   * Combines the finite-difference inertia force from {@code SwerveSetpointGenerator} with an
   * analytical external wheel force without double-counting acceleration. When both forces share
   * the same sign, the stronger magnitude wins (eliminating 1-tick finite-difference lag); when
   * opposing (for example, holding against an external push while decelerating), they sum cleanly.
   *
   * @param kinematicNewtons finite-difference wheel force from the setpoint step, in Newtons
   * @param externalNewtons analytical external wheel force feedforward, in Newtons
   * @return blended wheel longitudinal force in Newtons
   */
  public static double blendWheelForceNewtons(double kinematicNewtons, double externalNewtons) {
    if (!Double.isFinite(externalNewtons) || Math.abs(externalNewtons) <= 1e-9) {
      return kinematicNewtons;
    }
    if (!Double.isFinite(kinematicNewtons) || Math.abs(kinematicNewtons) <= 1e-9) {
      return externalNewtons;
    }
    if (kinematicNewtons * externalNewtons > 0.0) {
      return Math.copySign(
          Math.max(Math.abs(kinematicNewtons), Math.abs(externalNewtons)), externalNewtons);
    }
    return kinematicNewtons + externalNewtons;
  }
}
