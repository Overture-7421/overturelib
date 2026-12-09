// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private coupled linear-and-angular acceleration solver for off-center locked-pivot swerve
 * motion, scaling only the incremental step on top of steady centripetal orbit load.
 */
final class LockedPivotAccelSolver {
  private static final int kMaxPasses = 3;
  private static final double kConvergenceEps = 0.01;
  private static final double kMinTipLoadFraction = 0.12;
  private static final double kMinTipAccelMps2 = 0.5;
  private static final double kBrakingPowerDotThreshold = -0.05;
  private static final double kEps = 1e-6;

  /** Bundled base orbit and incremental step accelerations for one locked-pivot solve. */
  private record PivotProblem(
      double baseAx,
      double baseAy,
      double deltaAx,
      double deltaAy,
      double deltaAlpha,
      double trialScale,
      double powerDot) {}

  private final ChassisProfile profile;
  private final Translation2d[] moduleLocations;

  /**
   * Constructs a locked-pivot acceleration solver for {@code profile}.
   *
   * @param profile physical drivetrain specification
   */
  LockedPivotAccelSolver(ChassisProfile profile) {
    this.profile = profile;
    this.moduleLocations = profile.moduleLocations();
  }

  /**
   * Solves feasible {@code [ax, ay, alpha]} keeping the active off-center pivot planted under
   * friction, anti-tip, back-EMF, and supply-current limits.
   *
   * @param prev previous feasible setpoint
   * @param target desaturated desired chassis speeds
   * @param prevVx previous X velocity rotated into current frame, in m/s
   * @param prevVy previous Y velocity rotated into current frame, in m/s
   * @param prevOmega previous angular velocity, in rad/s
   * @param ctx shared physical constraint context
   * @return 3-element array {@code [ax, ay, alpha]} in m/s^2 and rad/s^2
   */
  double[] solve(
      SwerveSetpoint prev,
      ChassisSpeeds target,
      double prevVx,
      double prevVy,
      double prevOmega,
      SolverContext ctx) {
    double baseAx = (prev.chassisSpeeds.vxMetersPerSecond - prevVx) / ctx.dt();
    double baseAy = (prev.chassisSpeeds.vyMetersPerSecond - prevVy) / ctx.dt();
    double deltaAx = (target.vxMetersPerSecond - prev.chassisSpeeds.vxMetersPerSecond) / ctx.dt();
    double deltaAy = (target.vyMetersPerSecond - prev.chassisSpeeds.vyMetersPerSecond) / ctx.dt();
    double deltaAlpha = (target.omegaRadiansPerSecond - prevOmega) / ctx.dt();
    double trialScale =
        computeTrialScale(
            baseAx, baseAy, deltaAx, deltaAy, deltaAlpha, ctx.maxPhysicalLinearAccel());
    double powerDot = prevVx * deltaAx + prevVy * deltaAy + 0.25 * prevOmega * deltaAlpha;
    PivotProblem prob =
        new PivotProblem(baseAx, baseAy, deltaAx, deltaAy, deltaAlpha, trialScale, powerDot);
    double pivotScale = iterateScale(prob, ctx);
    return new double[] {
      baseAx + pivotScale * deltaAx, baseAy + pivotScale * deltaAy, pivotScale * deltaAlpha
    };
  }

  /** Computes the initial physical friction and yaw-torque upper bound on {@code pivotScale}. */
  private double computeTrialScale(
      double baseAx,
      double baseAy,
      double deltaAx,
      double deltaAy,
      double deltaAlpha,
      double maxPhysicalLinearAccel) {
    double avgRadius = profile.averageWheelRadiusMeters();
    double maxPhysicalAlpha =
        (profile.massKg() * maxPhysicalLinearAccel * avgRadius) / Math.max(0.5, profile.moiKgM2());
    double trialScale =
        TractionMath.maxCircleScale(baseAx, baseAy, deltaAx, deltaAy, maxPhysicalLinearAccel);
    if (Math.abs(deltaAlpha) > maxPhysicalAlpha && Math.abs(deltaAlpha) > kEps) {
      trialScale = Math.min(trialScale, maxPhysicalAlpha / Math.abs(deltaAlpha));
    }
    return trialScale;
  }

  /** Iterates weight transfer, wheel caps, and supply budget to converge {@code pivotScale}. */
  private double iterateScale(PivotProblem prob, SolverContext ctx) {
    double[] baseFx = new double[4];
    double[] baseFy = new double[4];
    double[] deltaFx = new double[4];
    double[] deltaFy = new double[4];
    double[] wheelCap = new double[4];
    double pivotScale = prob.trialScale();
    for (int pass = 0; pass < kMaxPasses; pass++) {
      double nextScale = runPass(prob, pivotScale, ctx, baseFx, baseFy, deltaFx, deltaFy, wheelCap);
      boolean converged = Math.abs(nextScale - pivotScale) < kConvergenceEps;
      pivotScale = nextScale;
      if (converged) {
        break;
      }
    }
    return pivotScale;
  }

  /** Executes one weight-transfer, force-cap, and battery-budget refinement pass. */
  private double runPass(
      PivotProblem prob,
      double pivotScale,
      SolverContext ctx,
      double[] baseFx,
      double[] baseFy,
      double[] deltaFx,
      double[] deltaFy,
      double[] wheelCap) {
    double tipCap = updateWheelCapsForPass(prob, pivotScale, ctx, wheelCap);
    double mass = profile.massKg();
    WheelForceMath.allocateWrenchByWeights(
        moduleLocations, wheelCap, mass * prob.baseAx(), mass * prob.baseAy(), 0.0, baseFx, baseFy);
    WheelForceMath.allocateWrenchByWeights(
        moduleLocations,
        wheelCap,
        mass * prob.deltaAx(),
        mass * prob.deltaAy(),
        profile.moiKgM2() * prob.deltaAlpha(),
        deltaFx,
        deltaFy);
    double wheelBound = Math.min(prob.trialScale(), tipCap);
    double nextScale =
        ctx.env().clampScaleToWheels(wheelBound, baseFx, baseFy, 1.0, deltaFx, deltaFy, wheelCap);
    return applySupplyBudget(prob, ctx, baseFx, baseFy, deltaFx, deltaFy, nextScale);
  }

  /** Scales {@code nextScale} downward if accelerating supply current exceeds the live budget. */
  private double applySupplyBudget(
      PivotProblem prob,
      SolverContext ctx,
      double[] baseFx,
      double[] baseFy,
      double[] deltaFx,
      double[] deltaFy,
      double nextScale) {
    double totalSupplyA =
        ctx.env()
            .estimateCombinedSupplyAmps(
                profile, baseFx, baseFy, 1.0, deltaFx, deltaFy, nextScale, ctx.battV());
    if (Double.isFinite(ctx.supplyCurrentBudgetA())
        && totalSupplyA > ctx.supplyCurrentBudgetA() + kEps
        && prob.powerDot() >= kBrakingPowerDotThreshold) {
      return nextScale * MathUtil.clamp(ctx.supplyCurrentBudgetA() / totalSupplyA, 0.0, 1.0);
    }
    return nextScale;
  }

  /** Evaluates normal loads with anti-tip capping and fills {@code wheelCap}. */
  private double updateWheelCapsForPass(
      PivotProblem prob, double pivotScale, SolverContext ctx, double[] wheelCap) {
    double ax = prob.baseAx() + pivotScale * prob.deltaAx();
    double ay = prob.baseAy() + pivotScale * prob.deltaAy();
    double[] loads = WeightTransferModel.computeNormalLoads(profile, ctx.com(), ax, ay);
    double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
    double tipCap = 1.0;
    if (minFrac < kMinTipLoadFraction && TractionMath.norm(ax, ay) > kMinTipAccelMps2) {
      tipCap = Math.max(0.0, pivotScale * (1.0 - (kMinTipLoadFraction - minFrac)));
      loads =
          WeightTransferModel.computeNormalLoads(
              profile,
              ctx.com(),
              prob.baseAx() + tipCap * prob.deltaAx(),
              prob.baseAy() + tipCap * prob.deltaAy());
    }
    WheelForceMath.computeWheelForceCaps(
        loads,
        ctx.mu(),
        ctx.perWheelGripScale(),
        SwerveSetpointGenerator.kTractionMargin,
        ctx.statorForceLimit(),
        wheelCap);
    return tipCap;
  }
}
