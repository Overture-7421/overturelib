// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/**
 * Package-private hardware seam between {@link SwerveModule} and its physical drive motor, turn
 * motor, and absolute encoder.
 *
 * <p>Satisfied by {@link PhoenixSwerveModuleIO} on robots and by an in-memory adapter in JUnit
 * tests, keeping wheel scaling, conditioning, deadband, standstill 0 V brake, and FOC/voltage
 * dispatch testable without Phoenix native libraries or vendor signal types.
 */
interface SwerveModuleIO {
  /** Reusable per-loop raw sensor snapshot populated by {@link #readInputs(Inputs)}. */
  final class Inputs {
    double drivePositionRotations;
    double driveVelocityRps;
    double turnAngleRotations;
    double turnVelocityRps;
    double driveVoltageV;
    double turnVoltageV;
    double driveFeedForward;
    double driveStatorCurrentA;
    double driveSupplyCurrentA;
    double driveTempC = Double.NaN;
    double turnTempC = Double.NaN;
  }

  /** Steer actuator output mode dispatched to a single module. */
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

  /** Drive actuator output mode dispatched to a single module. */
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
     * @param wheelRps desired wheel angular velocity, in rotations per second
     * @param feedForwardAmps stator current feedforward, in amps
     */
    record VelocityTorqueCurrent(double wheelRps, double feedForwardAmps) implements DriveCommand {}

    /**
     * Closed-loop voltage velocity control on Slot 0.
     *
     * @param wheelRps desired wheel angular velocity, in rotations per second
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

  /** Reads the latest cached hardware signals into {@code out}. */
  void readInputs(Inputs out);

  /** Dispatches one conditioned turn + drive actuator command to hardware. */
  void applyCommand(ModuleActuatorCommand command);

  /**
   * Applies Coast ({@code true}) or Brake ({@code false}) neutral mode to drive and turn motors.
   */
  default void setNeutralCoast(boolean coast) {}

  /** Dynamically updates this module's drive motor hardware supply-current limit, in amps. */
  default void setDriveSupplyCurrentLimit(double amps) {}

  /** Updates driver-station disconnection alerts for this module's devices. */
  void updateConnectionAlerts();
}
