// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve.dynamics;

import com.overture.lib.subsystems.swerve.ChassisForces;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.MathUtil;

/**
 * Package-private resolver converting a feasible {@link SwerveSetpoint} into grip-clamped,
 * braking-drag-compensated, and supply-budgeted per-module commands.
 */
final class ModuleCommandResolver {
  private static final double kBrakingDragCancelMinPowerW = 5.0;
  private static final double kMinWheelGripLimitAmps = 12.0;
  private static final double kMinSupplyBudgetScale = 0.15;
  private static final double kMaxFeedforwardVolts = 4.0;

  private final ChassisProfile profile;
  private final double brakeDragKSAmps;
  private final double brakeDragKVAmpsPerWheelRps;

  /**
   * Constructs a module command resolver with Slot 1 braking-drag compensation terms.
   *
   * @param profile physical drivetrain specification
   * @param brakeDragKSAmps static drag current cancelled during active braking, in amps
   * @param brakeDragKVAmpsPerWheelRps viscous drag current cancelled during braking, in A/rps
   */
  ModuleCommandResolver(
      ChassisProfile profile, double brakeDragKSAmps, double brakeDragKVAmpsPerWheelRps) {
    this.profile = profile;
    this.brakeDragKSAmps = brakeDragKSAmps;
    this.brakeDragKVAmpsPerWheelRps = brakeDragKVAmpsPerWheelRps;
  }

  /**
   * Resolves all four {@link ModuleCommand} entries from {@code setpoint} using live normal loads,
   * grip trims, optional external wheel/chassis force feedforward, and the active supply-current
   * budget.
   *
   * @param setpoint feasible swerve setpoint for this tick
   * @param filteredAccelX filtered robot-frame forward acceleration, in m/s^2
   * @param filteredAccelY filtered robot-frame leftward acceleration, in m/s^2
   * @param batteryVoltageV live battery voltage, in volts
   * @param mu active tire-carpet friction coefficient
   * @param gripTrim optional per-wheel TCS trims in {@code (0, 1]} (nullable)
   * @param effectiveBudgetA active drivetrain supply-current allowance, in amps
   * @param externalForces optional robot-relative chassis or per-wheel force feedforward (nullable)
   * @return 4-element array of resolved {@link ModuleCommand}s (FL, FR, BL, BR)
   */
  ModuleCommand[] resolve(
      SwerveSetpoint setpoint,
      double filteredAccelX,
      double filteredAccelY,
      double batteryVoltageV,
      double mu,
      double[] gripTrim,
      double effectiveBudgetA,
      ChassisForces externalForces) {
    double battV = MathUtil.clamp(batteryVoltageV, 6.0, 14.0);
    double[] liveLoadsN =
        WeightTransferModel.computeNormalLoads(
            profile, profile.currentCenterOfMass(), filteredAccelX, filteredAccelY);
    double[] externalWheelN =
        ChassisForceMath.resolveWheelLongitudinalNewtons(
            externalForces, profile.moduleLocations(), liveLoadsN, setpoint.moduleStates);
    double[] ffAmps = new double[4];
    double totalPosSupplyA =
        computeGripClampedAmps(setpoint, externalWheelN, liveLoadsN, mu, gripTrim, battV, ffAmps);
    double supplyScale =
        (Double.isFinite(effectiveBudgetA) && totalPosSupplyA > effectiveBudgetA + 1e-3)
            ? MathUtil.clamp(effectiveBudgetA / totalPosSupplyA, kMinSupplyBudgetScale, 1.0)
            : 1.0;
    return assembleCommands(setpoint, ffAmps, supplyScale);
  }

  /** Computes braking-compensated, grip-clamped feedforward amps and total positive supply draw. */
  private double computeGripClampedAmps(
      SwerveSetpoint setpoint,
      double[] externalWheelN,
      double[] liveLoadsN,
      double mu,
      double[] gripTrim,
      double battV,
      double[] outAmps) {
    double ampsPerNewton = profile.statorAmpsPerNewton();
    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double wheelCirc = Math.PI * 2.0 * profile.wheelRadiusMeters();
    double statorCeilingA = profile.statorCurrentLimitAmps();
    double totalPosSupplyA = 0.0;

    for (int i = 0; i < 4; i++) {
      double wheelNewtons = setpoint.wheelFeedforwardNewtons[i];
      if (externalWheelN != null) {
        wheelNewtons = ChassisForceMath.blendWheelForceNewtons(wheelNewtons, externalWheelN[i]);
      }
      double rawAmps = wheelNewtons * ampsPerNewton;
      double wheelVel = setpoint.moduleStates[i].speedMetersPerSecond;
      if (rawAmps * wheelVel < -kBrakingDragCancelMinPowerW) {
        double wheelRpsAbs = Math.abs(wheelVel) / wheelCirc;
        rawAmps -=
            Math.copySign(brakeDragKSAmps + brakeDragKVAmpsPerWheelRps * wheelRpsAbs, wheelVel);
      }
      double trim = gripTrim != null ? gripTrim[i] : 1.0;
      double gripLimitN = SwerveSetpointGenerator.kTractionMargin * mu * liveLoadsN[i] * trim;
      double gripLimitA =
          MathUtil.clamp(gripLimitN * ampsPerNewton, kMinWheelGripLimitAmps, statorCeilingA);
      outAmps[i] = MathUtil.clamp(rawAmps, -gripLimitA, gripLimitA);
      if (outAmps[i] * wheelVel > 0.0) {
        totalPosSupplyA +=
            profile.estimateSupplyCurrentAmps(outAmps[i] * newtonsPerAmp, wheelVel, battV);
      }
    }
    return totalPosSupplyA;
  }

  /** Applies positive-power supply scaling and builds the 4 {@link ModuleCommand} records. */
  private ModuleCommand[] assembleCommands(
      SwerveSetpoint setpoint, double[] ffAmps, double supplyScale) {
    double motorROhms = profile.driveMotorResistanceOhms();
    ModuleCommand[] commands = new ModuleCommand[4];
    for (int i = 0; i < 4; i++) {
      double wheelVel = setpoint.moduleStates[i].speedMetersPerSecond;
      double amps =
          (supplyScale < 1.0 && ffAmps[i] * wheelVel > 0.0) ? ffAmps[i] * supplyScale : ffAmps[i];
      double volts = MathUtil.clamp(amps * motorROhms, -kMaxFeedforwardVolts, kMaxFeedforwardVolts);
      commands[i] =
          new ModuleCommand(
              setpoint.moduleStates[i],
              setpoint.azimuthVelocitiesRadPerSec[i],
              setpoint.wheelFeedforwardAccelMps2[i],
              amps,
              volts);
    }
    return commands;
  }
}
