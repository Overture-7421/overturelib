// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Package-private per-wheel velocity direction and back-EMF forward force envelope shared across
 * {@link SwerveSetpointGenerator} solvers.
 */
final class WheelEnvelope {
  static final double kDirectionMinSpeedMps = 0.10;

  final double[] speed = new double[4];
  final double[] dirX = new double[4];
  final double[] dirY = new double[4];
  final double[] voltForceCap = new double[4];

  /** Constructs a zeroed 4-wheel velocity envelope. */
  WheelEnvelope() {}

  /**
   * Computes each wheel's current speed, unit velocity direction, and back-EMF forward force cap at
   * live battery voltage.
   *
   * @param profile physical drivetrain specification
   * @param prev previous feasible setpoint
   * @param prevVx previous forward velocity rotated into current robot frame, in m/s
   * @param prevVy previous leftward velocity rotated into current robot frame, in m/s
   * @param prevOmega previous yaw angular velocity, in rad/s
   * @param battV live battery voltage, in volts
   * @param statorForceLimit single-wheel stator force ceiling, in Newtons
   * @return populated {@code WheelEnvelope}
   */
  static WheelEnvelope compute(
      ChassisProfile profile,
      SwerveSetpoint prev,
      double prevVx,
      double prevVy,
      double prevOmega,
      double battV,
      double statorForceLimit) {
    WheelEnvelope env = new WheelEnvelope();
    for (int i = 0; i < 4; i++) {
      Translation2d loc = profile.moduleLocation(i);
      double vix = prevVx - prevOmega * loc.getY();
      double viy = prevVy + prevOmega * loc.getX();
      double spd = TractionMath.norm(vix, viy);
      env.speed[i] = spd;
      if (spd > kDirectionMinSpeedMps) {
        env.dirX[i] = vix / spd;
        env.dirY[i] = viy / spd;
        env.voltForceCap[i] = profile.maxMotorForceNewtons(spd, battV, true);
      } else {
        env.dirX[i] = prev.moduleStates[i].angle.getCos();
        env.dirY[i] = prev.moduleStates[i].angle.getSin();
        env.voltForceCap[i] = statorForceLimit;
      }
    }
    return env;
  }

  /**
   * Estimates total drivetrain supply current (A) for a linear combination {@code baseScale * base
   * + deltaScale * delta} of per-wheel planar forces.
   *
   * @param profile physical drivetrain specification
   * @param baseFx base per-wheel X forces, in Newtons
   * @param baseFy base per-wheel Y forces, in Newtons
   * @param baseScale multiplier applied to {@code base}
   * @param deltaFx delta per-wheel X forces, in Newtons
   * @param deltaFy delta per-wheel Y forces, in Newtons
   * @param deltaScale multiplier applied to {@code delta}
   * @param battV live battery voltage, in volts
   * @return estimated total supply current across all four drive motors, in amps
   */
  double estimateCombinedSupplyAmps(
      ChassisProfile profile,
      double[] baseFx,
      double[] baseFy,
      double baseScale,
      double[] deltaFx,
      double[] deltaFy,
      double deltaScale,
      double battV) {
    double total = 0.0;
    for (int i = 0; i < 4; i++) {
      double fx = baseScale * baseFx[i] + deltaScale * deltaFx[i];
      double fy = baseScale * baseFy[i] + deltaScale * deltaFy[i];
      double fPar = WheelForceMath.projectAlong(fx, fy, dirX[i], dirY[i]);
      total += profile.estimateSupplyCurrentAmps(fPar, speed[i], battV);
    }
    return total;
  }

  /**
   * Computes the largest scale factor in {@code [0, initialCap]} keeping all four wheels inside
   * their friction circles {@code wheelCap} and forward back-EMF limits.
   *
   * @param initialCap initial upper bound on scale
   * @param baseFx base per-wheel X forces, in Newtons
   * @param baseFy base per-wheel Y forces, in Newtons
   * @param baseScale multiplier applied to {@code base}
   * @param deltaFx delta per-wheel X forces, in Newtons
   * @param deltaFy delta per-wheel Y forces, in Newtons
   * @param wheelCap per-wheel friction/stator force limits, in Newtons
   * @return feasible scale in {@code [0, 1]}
   */
  double clampScaleToWheels(
      double initialCap,
      double[] baseFx,
      double[] baseFy,
      double baseScale,
      double[] deltaFx,
      double[] deltaFy,
      double[] wheelCap) {
    double scale = initialCap;
    for (int i = 0; i < 4; i++) {
      double bx = baseFx[i] * baseScale;
      double by = baseFy[i] * baseScale;
      scale =
          Math.min(scale, TractionMath.maxCircleScale(bx, by, deltaFx[i], deltaFy[i], wheelCap[i]));
      if (speed[i] > kDirectionMinSpeedMps) {
        double bPar = WheelForceMath.projectAlong(bx, by, dirX[i], dirY[i]);
        double dPar = WheelForceMath.projectAlong(deltaFx[i], deltaFy[i], dirX[i], dirY[i]);
        scale = Math.min(scale, TractionMath.maxHalfPlaneScale(bPar, dPar, voltForceCap[i]));
      }
    }
    return MathUtil.clamp(scale, 0.0, 1.0);
  }
}
