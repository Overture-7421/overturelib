// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Package-private unconstrained chassis acceleration solver using demand-weighted Pareto
 * friction-circle allocation (yaw slice -> linear fill -> yaw headroom expansion).
 */
final class FreeMotionAccelSolver {
  private static final int kMaxPasses = 3;
  private static final double kConvergenceEps = 0.01;
  private static final double kMinTipLoadFraction = 0.12;
  private static final double kMinTipAccelMps2 = 0.5;
  private static final double kFreeMotionMinTipScale = 0.25;
  private static final double kMinSupplyBudgetScale = 0.15;
  private static final double kBrakingPowerDotThreshold = -0.05;
  private static final double kMinLinearDemandRatio = 0.025;
  private static final double kSpinBrakingProductThreshold = -0.5;
  private static final double kEps = 1e-6;

  /** Bundled physically clamped demand and Pareto weights for one free-motion solve. */
  private record ParetoProblem(
      double reqAx,
      double reqAy,
      double reqAlpha,
      double powerDot,
      boolean hasLinearReq,
      boolean brakingSpin,
      double yawReserveFrac) {}

  private final ChassisProfile profile;
  private final Translation2d[] moduleLocations;

  /**
   * Constructs a free-motion Pareto acceleration solver for {@code profile}.
   *
   * @param profile physical drivetrain specification
   */
  FreeMotionAccelSolver(ChassisProfile profile) {
    this.profile = profile;
    this.moduleLocations = profile.moduleLocations();
  }

  /**
   * Solves feasible {@code [ax, ay, alpha]} for unconstrained driving under traction, anti-tip,
   * back-EMF, and battery-budget limits.
   *
   * @param target desaturated desired chassis speeds
   * @param prevVx previous X velocity rotated into current frame, in m/s
   * @param prevVy previous Y velocity rotated into current frame, in m/s
   * @param prevOmega previous angular velocity, in rad/s
   * @param ctx shared physical constraint context
   * @return 3-element array {@code [ax, ay, alpha]} in m/s^2 and rad/s^2
   */
  double[] solve(
      ChassisSpeeds target, double prevVx, double prevVy, double prevOmega, SolverContext ctx) {
    double[] clamped =
        clampRequestedAccels(
            target, prevVx, prevVy, prevOmega, ctx.dt(), ctx.maxPhysicalLinearAccel());
    double reqAx = clamped[0];
    double reqAy = clamped[1];
    double reqAlpha = clamped[2];
    double powerDot = prevVx * reqAx + prevVy * reqAy + 0.25 * prevOmega * reqAlpha;
    double uLin =
        MathUtil.clamp(
            TractionMath.norm(reqAx, reqAy) / Math.max(kEps, ctx.maxPhysicalLinearAccel()),
            0.0,
            1.0);
    double uYaw = MathUtil.clamp(Math.abs(reqAlpha) / Math.max(kEps, clamped[3]), 0.0, 1.0);
    boolean hasLinearReq = uLin > kMinLinearDemandRatio;
    boolean brakingSpin = (prevOmega * reqAlpha) < kSpinBrakingProductThreshold;
    double yawReserveFrac =
        TractionMath.computeYawReserveFraction(uLin, uYaw, hasLinearReq, brakingSpin);
    ParetoProblem prob =
        new ParetoProblem(
            reqAx, reqAy, reqAlpha, powerDot, hasLinearReq, brakingSpin, yawReserveFrac);
    return iteratePareto(prob, ctx);
  }

  /** Clamps requested linear and angular accelerations to physical ceiling bounds. */
  private double[] clampRequestedAccels(
      ChassisSpeeds target,
      double prevVx,
      double prevVy,
      double prevOmega,
      double dt,
      double maxPhysicalLinearAccel) {
    double reqAx = (target.vxMetersPerSecond - prevVx) / dt;
    double reqAy = (target.vyMetersPerSecond - prevVy) / dt;
    double reqAlpha = (target.omegaRadiansPerSecond - prevOmega) / dt;
    double reqLinAccel = TractionMath.norm(reqAx, reqAy);
    double linClamp =
        (reqLinAccel > maxPhysicalLinearAccel && reqLinAccel > kEps)
            ? maxPhysicalLinearAccel / reqLinAccel
            : 1.0;
    double avgRadius = profile.averageWheelRadiusMeters();
    double maxPhysicalAlpha =
        (profile.massKg() * maxPhysicalLinearAccel * avgRadius) / Math.max(0.5, profile.moiKgM2());
    double angClamp =
        (Math.abs(reqAlpha) > maxPhysicalAlpha && Math.abs(reqAlpha) > kEps)
            ? maxPhysicalAlpha / Math.abs(reqAlpha)
            : 1.0;
    return new double[] {reqAx * linClamp, reqAy * linClamp, reqAlpha * angClamp, maxPhysicalAlpha};
  }

  /** Iterates weight transfer and Pareto linear/yaw allocation until convergence. */
  private double[] iteratePareto(ParetoProblem prob, SolverContext ctx) {
    double linScale = 1.0;
    double angScale = 1.0;
    double[] tauFx = new double[4];
    double[] tauFy = new double[4];
    double[] linFx = new double[4];
    double[] linFy = new double[4];
    double[] wheelCap = new double[4];
    double[] scales = new double[2];

    for (int pass = 0; pass < kMaxPasses; pass++) {
      runPass(prob, linScale, ctx, tauFx, tauFy, linFx, linFy, wheelCap, scales);
      boolean converged =
          Math.abs(scales[0] - linScale) < kConvergenceEps
              && Math.abs(scales[1] - angScale) < kConvergenceEps;
      linScale = scales[0];
      angScale = scales[1];
      if (converged) {
        break;
      }
    }
    return new double[] {
      prob.reqAx() * linScale, prob.reqAy() * linScale, prob.reqAlpha() * angScale
    };
  }

  /**
   * Executes one 3-step Pareto pass, writing {@code [nextLinScale, nextAngScale]} to {@code out}.
   */
  private void runPass(
      ParetoProblem prob,
      double linScale,
      SolverContext ctx,
      double[] tauFx,
      double[] tauFy,
      double[] linFx,
      double[] linFy,
      double[] wheelCap,
      double[] outScales) {
    double tipCap = updateWheelCapsForPass(prob, linScale, ctx, wheelCap);
    WheelForceMath.allocateWrenchByWeights(
        moduleLocations, wheelCap, 0.0, 0.0, profile.moiKgM2() * prob.reqAlpha(), tauFx, tauFy);
    double baseAngScale =
        solveYawReserveSlice(
            tauFx, tauFy, wheelCap, prob.yawReserveFrac(), prob.hasLinearReq(), ctx.env());

    WheelForceMath.allocateWrenchByWeights(
        moduleLocations,
        wheelCap,
        profile.massKg() * prob.reqAx(),
        profile.massKg() * prob.reqAy(),
        0.0,
        linFx,
        linFy);
    double nextLinScale =
        solveLinearFillSlice(tipCap, baseAngScale, tauFx, tauFy, linFx, linFy, wheelCap, prob, ctx);
    double nextAngScale =
        expandYawHeadroom(
            baseAngScale, nextLinScale, tauFx, tauFy, linFx, linFy, wheelCap, prob, ctx);
    outScales[0] = nextLinScale;
    outScales[1] = nextAngScale;
  }

  /** Computes anti-tip capped normal loads and fills {@code wheelCap} for one solver pass. */
  private double updateWheelCapsForPass(
      ParetoProblem prob, double linScale, SolverContext ctx, double[] wheelCap) {
    double ax = prob.reqAx() * linScale;
    double ay = prob.reqAy() * linScale;
    double[] loads = WeightTransferModel.computeNormalLoads(profile, ctx.com(), ax, ay);
    double minFrac = WeightTransferModel.minLoadFraction(loads, profile.massKg());
    double tipCap = 1.0;
    if (minFrac < kMinTipLoadFraction && TractionMath.norm(ax, ay) > kMinTipAccelMps2) {
      tipCap = Math.max(kFreeMotionMinTipScale, linScale * (1.0 - (kMinTipLoadFraction - minFrac)));
      loads =
          WeightTransferModel.computeNormalLoads(
              profile, ctx.com(), prob.reqAx() * tipCap, prob.reqAy() * tipCap);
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

  /** Step 1: bounds the reserved yaw torque slice to {@code yawReserveFrac} of each wheel cap. */
  private double solveYawReserveSlice(
      double[] tauFx,
      double[] tauFy,
      double[] wheelCap,
      double yawReserveFrac,
      boolean hasLinearReq,
      WheelEnvelope env) {
    double baseAngScale = 1.0;
    for (int i = 0; i < 4; i++) {
      double fYawCap = wheelCap[i] * yawReserveFrac;
      double fYawMag = TractionMath.norm(tauFx[i], tauFy[i]);
      if (fYawMag > fYawCap + kEps && fYawMag > kEps) {
        baseAngScale = Math.min(baseAngScale, fYawCap / fYawMag);
      }
      if (!hasLinearReq && env.speed[i] > WheelEnvelope.kDirectionMinSpeedMps) {
        double tPar = WheelForceMath.projectAlong(tauFx[i], tauFy[i], env.dirX[i], env.dirY[i]);
        baseAngScale =
            Math.min(baseAngScale, TractionMath.maxHalfPlaneScale(0.0, tPar, env.voltForceCap[i]));
      }
    }
    return MathUtil.clamp(baseAngScale, 0.0, 1.0);
  }

  /** Step 2: fills remaining tire grip, back-EMF, and battery budget with linear acceleration. */
  private double solveLinearFillSlice(
      double tipCap,
      double baseAngScale,
      double[] tauFx,
      double[] tauFy,
      double[] linFx,
      double[] linFy,
      double[] wheelCap,
      ParetoProblem prob,
      SolverContext ctx) {
    double nextLinScale =
        ctx.env().clampScaleToWheels(tipCap, tauFx, tauFy, baseAngScale, linFx, linFy, wheelCap);
    double linSupplyA =
        ctx.env()
            .estimateCombinedSupplyAmps(
                profile, tauFx, tauFy, baseAngScale, linFx, linFy, nextLinScale, ctx.battV());
    if (Double.isFinite(ctx.supplyCurrentBudgetA())
        && linSupplyA > ctx.supplyCurrentBudgetA() + kEps
        && prob.powerDot() >= kBrakingPowerDotThreshold
        && prob.hasLinearReq()) {
      nextLinScale *=
          MathUtil.clamp(ctx.supplyCurrentBudgetA() / linSupplyA, kMinSupplyBudgetScale, 1.0);
    }
    return nextLinScale;
  }

  /** Step 3: expands yaw acceleration into unused grip and motor headroom after linear fill. */
  private double expandYawHeadroom(
      double baseAngScale,
      double nextLinScale,
      double[] tauFx,
      double[] tauFy,
      double[] linFx,
      double[] linFy,
      double[] wheelCap,
      ParetoProblem prob,
      SolverContext ctx) {
    double expanded =
        ctx.env().clampScaleToWheels(1.0, linFx, linFy, nextLinScale, tauFx, tauFy, wheelCap);
    double nextAngScale = MathUtil.clamp(Math.max(expanded, baseAngScale), 0.0, 1.0);
    if (!prob.hasLinearReq()
        && !prob.brakingSpin()
        && Double.isFinite(ctx.supplyCurrentBudgetA())) {
      double spinSupplyA =
          ctx.env()
              .estimateCombinedSupplyAmps(
                  profile, tauFx, tauFy, 0.0, tauFx, tauFy, nextAngScale, ctx.battV());
      if (spinSupplyA > ctx.supplyCurrentBudgetA() + kEps
          && prob.powerDot() >= kBrakingPowerDotThreshold) {
        nextAngScale *=
            MathUtil.clamp(ctx.supplyCurrentBudgetA() / spinSupplyA, kMinSupplyBudgetScale, 1.0);
      }
    }
    return nextAngScale;
  }
}
