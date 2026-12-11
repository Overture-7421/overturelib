// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Traction-, COM-, and battery-budget-constrained swerve setpoint generator.
 *
 * <p>Given the previous feasible setpoint and a desired robot-relative velocity, this generator
 * computes the largest physically feasible acceleration step over {@code dt} such that:
 *
 * <ol>
 *   <li>Every wheel stays inside its per-wheel tire friction circle {@code mu * N_i(COM, accel)}.
 *   <li>Every drive motor stays inside its stator current and back-EMF voltage envelope at live
 *       battery voltage.
 *   <li>Every wheel maintains a minimum normal-load margin (automatic anti-tip protection).
 *   <li>Total accelerating drivetrain supply current stays within the live battery current budget
 *       (braking draws no supply power and is never throttled by battery budget).
 * </ol>
 *
 * <p>Because all constraints are physical, the generator is completely teleop/auto agnostic: both
 * driver inputs and path followers pass through the exact same loop.
 */
public final class SwerveSetpointGenerator {
  private static final double kMinTipLoadFraction = 0.12;
  static final double kTractionMargin = 0.96;
  private static final double kPivotCentripetalReserveFraction = 0.84;
  private static final double kEps = 1e-6;

  private final ChassisProfile profile;
  private final SwerveDriveKinematics kinematics;
  private final LockedPivotAccelSolver lockedPivotSolver;
  private final FreeMotionAccelSolver freeMotionSolver;
  private final SetpointBuilder setpointBuilder;

  /**
   * Constructs a physics-constrained setpoint generator for {@code profile} and {@code kinematics}.
   * Owned internally by {@link DrivetrainDynamics} and usable directly in trajectory or dynamics
   * simulations.
   *
   * @param profile physical drivetrain specification
   * @param kinematics matching 4-module swerve kinematics
   */
  public SwerveSetpointGenerator(ChassisProfile profile, SwerveDriveKinematics kinematics) {
    this.profile = profile;
    this.kinematics = kinematics;
    this.lockedPivotSolver = new LockedPivotAccelSolver(profile);
    this.freeMotionSolver = new FreeMotionAccelSolver(profile);
    this.setpointBuilder = new SetpointBuilder(profile, kinematics);
  }

  /**
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds} rotating around the
   * chassis center. Use this overload when no off-center pivot point is active.
   *
   * @param prev previous feasible setpoint
   * @param desiredSpeeds requested robot-relative velocities
   * @param dtSeconds loop period in seconds
   * @param batteryVoltageV live battery voltage in volts
   * @param currentCoF active tire-carpet friction coefficient (static or online-adapted)
   * @param supplyCurrentBudgetA maximum allowed total drivetrain supply current (A), or {@link
   *     Double#POSITIVE_INFINITY} for unlimited
   * @param perWheelGripScale optional per-wheel traction trim in {@code (0, 1]} (null = all 1.0)
   * @return next physically feasible setpoint with exact per-wheel feedforward force and accel
   */
  public SwerveSetpoint generate(
      SwerveSetpoint prev,
      ChassisVelocities desiredSpeeds,
      double dtSeconds,
      double batteryVoltageV,
      double currentCoF,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale) {
    return generate(
        prev,
        desiredSpeeds,
        dtSeconds,
        batteryVoltageV,
        currentCoF,
        supplyCurrentBudgetA,
        perWheelGripScale,
        Translation2d.ZERO);
  }

  /**
   * Advances the setpoint by {@code dtSeconds} toward {@code desiredSpeeds} while optionally
   * keeping an off-center {@code centerOfRotation} strictly planted under traction, anti-tip, and
   * battery limits. Called every tick by {@link DrivetrainDynamics#step}.
   *
   * @param prev previous feasible setpoint
   * @param desiredSpeeds requested robot-relative velocities at chassis center
   * @param dtSeconds loop period in seconds
   * @param batteryVoltageV live battery voltage in volts
   * @param currentCoF active tire-carpet friction coefficient (static or online-adapted)
   * @param supplyCurrentBudgetA maximum allowed total drivetrain supply current (A), or {@link
   *     Double#POSITIVE_INFINITY} for unlimited
   * @param perWheelGripScale optional per-wheel traction trim in {@code (0, 1]} (null = all 1.0)
   * @param centerOfRotation active robot-frame center of rotation (meters); pass {@link
   *     Translation2d#ZERO} for normal driving
   * @return next physically feasible setpoint with exact per-wheel feedforward force and accel
   */
  public SwerveSetpoint generate(
      SwerveSetpoint prev,
      ChassisVelocities desiredSpeeds,
      double dtSeconds,
      double batteryVoltageV,
      double currentCoF,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale,
      Translation2d centerOfRotation) {
    double dt = Math.clamp(dtSeconds, 1e-3, 0.1);
    double prevOmega = prev.chassisSpeeds.omega;
    double[] prevVel = new double[2];
    TractionMath.rotateVelocityIntoNextFrame(
        prev.chassisSpeeds.vx, prev.chassisSpeeds.vy, prevOmega * dt, prevVel);
    SolverContext ctx =
        buildContext(
            prev,
            prevVel,
            prevOmega,
            dt,
            batteryVoltageV,
            currentCoF,
            supplyCurrentBudgetA,
            perWheelGripScale);
    return solveAndBuild(prev, desiredSpeeds, prevVel, prevOmega, ctx, centerOfRotation);
  }

  /**
   * Desaturates demand, runs the active motion solver, and builds the next {@link SwerveSetpoint}.
   */
  private SwerveSetpoint solveAndBuild(
      SwerveSetpoint prev,
      ChassisVelocities desiredSpeeds,
      double[] prevVel,
      double prevOmega,
      SolverContext ctx,
      Translation2d centerOfRotation) {
    boolean lockPivot = centerOfRotation != null && centerOfRotation.getNorm() > 1e-4;
    double maxSpeed = profile.maxModuleSpeedMetersPerSec();
    ChassisVelocities target =
        desaturateChassisSpeeds(
            clampPivotOrbitSpeed(
                desiredSpeeds, centerOfRotation, ctx.com(), ctx.maxPhysicalLinearAccel()),
            maxSpeed);
    double[] solvedAccel =
        lockPivot
            ? lockedPivotSolver.solve(prev, target, prevVel[0], prevVel[1], prevOmega, ctx)
            : freeMotionSolver.solve(target, prevVel[0], prevVel[1], prevOmega, ctx);
    return setpointBuilder.build(
        prev,
        target,
        prevVel[0],
        prevVel[1],
        prevOmega,
        solvedAccel,
        ctx,
        maxSpeed,
        lockPivot,
        centerOfRotation);
  }

  /** Clamps live physical parameters and precomputes the per-wheel velocity/back-EMF envelope. */
  private SolverContext buildContext(
      SwerveSetpoint prev,
      double[] prevVel,
      double prevOmega,
      double dt,
      double batteryVoltageV,
      double currentCoF,
      double supplyCurrentBudgetA,
      double[] perWheelGripScale) {
    double battV = Math.clamp(batteryVoltageV, 6.0, 14.0);
    double mu = Math.clamp(currentCoF, 0.3, 1.8);
    Translation3d com = profile.currentCenterOfMass();
    double maxPhysicalLinearAccel =
        TractionMath.computeMaxPhysicalLinearAccel(
            mu, com.getZ(), profile.minSupportMarginMeters(com), kMinTipLoadFraction);
    double statorForceLimit = profile.maxMotorForceNewtons(0.0, battV, false);
    WheelEnvelope env =
        WheelEnvelope.compute(
            profile, prev, prevVel[0], prevVel[1], prevOmega, battV, statorForceLimit);
    return new SolverContext(
        dt,
        com,
        mu,
        battV,
        statorForceLimit,
        maxPhysicalLinearAccel,
        supplyCurrentBudgetA,
        perWheelGripScale,
        env);
  }

  /**
   * Bounds spin rate around an off-center pivot so centrifugal orbit load stays inside tire
   * friction and anti-tip limits.
   */
  private ChassisVelocities clampPivotOrbitSpeed(
      ChassisVelocities desiredSpeeds,
      Translation2d centerOfRotation,
      Translation3d com,
      double maxPhysicalLinearAccel) {
    if (centerOfRotation == null
        || centerOfRotation.getNorm() <= 1e-4
        || Math.abs(desiredSpeeds.omega) <= kEps) {
      return desiredSpeeds;
    }
    double px = centerOfRotation.getX();
    double py = centerOfRotation.getY();
    double maxPivotOmega =
        TractionMath.computeMaxPivotOmega(
            maxPhysicalLinearAccel,
            px,
            py,
            com.getX(),
            com.getY(),
            kPivotCentripetalReserveFraction);
    if (Math.abs(desiredSpeeds.omega) <= maxPivotOmega) {
      return desiredSpeeds;
    }
    double vxAtPivot = desiredSpeeds.vx - desiredSpeeds.omega * py;
    double vyAtPivot = desiredSpeeds.vy + desiredSpeeds.omega * px;
    double clampedOmega = Math.copySign(maxPivotOmega, desiredSpeeds.omega);
    return new ChassisVelocities(
        vxAtPivot + clampedOmega * py, vyAtPivot - clampedOmega * px, clampedOmega);
  }

  /** Proportionally scales chassis velocities when any wheel exceeds {@code maxSpeed}. */
  private ChassisVelocities desaturateChassisSpeeds(ChassisVelocities desired, double maxSpeed) {
    SwerveModuleVelocity[] raw = kinematics.toSwerveModuleVelocities(desired);
    double highest = 0.0;
    for (SwerveModuleVelocity m : raw) {
      highest = Math.max(highest, Math.abs(m.velocity));
    }
    if (highest <= maxSpeed || highest < kEps) {
      return desired;
    }
    double s = maxSpeed / highest;
    return new ChassisVelocities(desired.vx * s, desired.vy * s, desired.omega * s);
  }
}
