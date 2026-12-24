// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.kinematics.SwerveModulePosition;

/**
 * Package-private conditioned four-corner actuator command crossing the {@link DrivetrainIO} seam.
 *
 * <p>All closed-loop wheel conditioning, X-mode locking, and drive/steer SysId modes resolve into
 * per-corner {@link ModuleActuatorCommand}s in {@link SwerveModule} above {@link DrivetrainIO} so
 * production and in-memory test adapters receive identical actuator commands.
 *
 * @param modules four conditioned corner actuator commands (FL, FR, BL, BR)
 */
record DrivetrainCommand(ModuleActuatorCommand[] modules) {

  /** Steer actuator output mode dispatched to a single swerve corner. */
  sealed interface TurnCommand
      permits TurnCommand.ZeroVolts, TurnCommand.Position, TurnCommand.OpenLoopVoltage {
    /** Holds zero volts on the azimuth motor inside the turn deadband. */
    record ZeroVolts() implements TurnCommand {}

    /**
     * Closed-loop azimuth position target and velocity feedforward.
     *
     * @param targetRotations desired wheel azimuth, in rotations
     * @param velocityRps desired azimuth angular velocity feedforward, in rotations per second
     * @param enableFoc {@code true} to enable Phoenix Pro FOC on the steer motor
     */
    record Position(double targetRotations, double velocityRps, boolean enableFoc)
        implements TurnCommand {}

    /**
     * Open-loop steer motor voltage for steer SysId characterization.
     *
     * @param volts applied turn motor voltage, in volts
     * @param enableFoc {@code true} to enable Phoenix Pro FOC on the steer motor
     */
    record OpenLoopVoltage(double volts, boolean enableFoc) implements TurnCommand {}
  }

  /** Drive actuator output mode dispatched to a single swerve corner. */
  sealed interface DriveCommand
      permits DriveCommand.IdleBrake,
          DriveCommand.VelocityTorqueCurrent,
          DriveCommand.VelocityVoltage,
          DriveCommand.OpenLoopVoltage {
    /** Commands passive 0 V neutral brake at standstill. */
    record IdleBrake() implements DriveCommand {}

    /**
     * Closed-loop 1 kHz torque-current velocity control on Slot 1.
     *
     * @param wheelRps desired wheel angular velocity (coupling-compensated), in rotations per
     *     second
     * @param feedForwardAmps stator current feedforward, in amps
     */
    record VelocityTorqueCurrent(double wheelRps, double feedForwardAmps) implements DriveCommand {}

    /**
     * Closed-loop voltage velocity control on Slot 0.
     *
     * @param wheelRps desired wheel angular velocity (coupling-compensated), in rotations per
     *     second
     * @param wheelAccelRps2 desired wheel angular acceleration feedforward, in rot/s^2
     * @param feedForwardVolts voltage feedforward, in volts
     * @param enableFoc {@code true} to enable Phoenix Pro FOC on the drive motor
     * @param brakeOverride {@code true} to override neutral mode to brake (e.g. X-mode)
     */
    record VelocityVoltage(
        double wheelRps,
        double wheelAccelRps2,
        double feedForwardVolts,
        boolean enableFoc,
        boolean brakeOverride)
        implements DriveCommand {}

    /**
     * Open-loop drive motor voltage for drive SysId characterization.
     *
     * @param volts applied drive voltage, in volts
     * @param enableFoc {@code true} to enable Phoenix Pro FOC on the drive motor
     */
    record OpenLoopVoltage(double volts, boolean enableFoc) implements DriveCommand {}
  }

  /**
   * Combined steer and drive actuator command applied atomically for one corner.
   *
   * @param turn steer motor command
   * @param drive drive motor command
   */
  record ModuleActuatorCommand(TurnCommand turn, DriveCommand drive) {}

  /** Returns a defensive copy of the four measured swerve module positions. */
  static SwerveModulePosition[] copyModulePositions(SwerveModulePosition[] src) {
    SwerveModulePosition[] copy = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      copy[i] = new SwerveModulePosition(src[i].distanceMeters, src[i].angle);
    }
    return copy;
  }
}
