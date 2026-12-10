// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import java.util.Objects;
import java.util.function.DoubleConsumer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;

/**
 * Internal helper shared by {@link ElevatorMechanism}, {@link ArmMechanism}, and {@link
 * TurretMechanism} to run <em>hard-stop homing</em> (driving gently into a physical end-stop until
 * velocity settles and optionally stator current rises, then resetting zero).
 */
final class MechanismHomingHelper {
  private final HomingConfig config;
  private boolean homed;
  private double contactDwellSeconds = 0.0;
  private boolean contactLatched = false;

  /**
   * Creates a homing helper for optional {@code config}. If no homing config is provided (or if
   * homing is not required before closed-loop moves), the mechanism starts marked as ready.
   *
   * @param config optional hard-stop homing settings (may be {@code null})
   */
  MechanismHomingHelper(HomingConfig config) {
    this.config = config;
    this.homed = config == null || !config.requireHomingBeforeClosedLoop();
  }

  /**
   * Returns {@code true} if the mechanism's zero position is trusted (either homed, manually reset,
   * or homing is not required).
   *
   * @return {@code true} when homed
   */
  boolean isHomed() {
    return homed;
  }

  /** Marks the mechanism as homed (called after {@code resetPosition} or absolute seeding). */
  void markHomed() {
    homed = true;
  }

  /**
   * Returns {@code true} when automatic closed-loop position commands are allowed to move the
   * mechanism.
   *
   * @return {@code true} when homed or when pre-homing lock is disabled
   */
  boolean isClosedLoopAllowed() {
    return config == null || !config.requireHomingBeforeClosedLoop() || homed;
  }

  /**
   * Updates the hard-stop contact <em>debounce</em> (continuous wait) timer once per periodic tick
   * using velocity in user units (m/s or deg/s) and peak stator current.
   *
   * @param velocityUserUnitsPerSec measured speed in m/s or deg/s
   * @param maxStatorCurrentAmps peak motor-winding (stator) current, in amps
   * @param dtSeconds elapsed loop time in seconds
   */
  void update(double velocityUserUnitsPerSec, double maxStatorCurrentAmps, double dtSeconds) {
    if (config == null) {
      contactDwellSeconds = 0.0;
      contactLatched = false;
      return;
    }
    boolean touching =
        MechanismMath.isHomingContactDetected(
            velocityUserUnitsPerSec,
            maxStatorCurrentAmps,
            config.velocityThresholdUnitsPerSec(),
            config.minStatorCurrentAmps());
    contactDwellSeconds =
        MechanismMath.updateDwellSeconds(contactDwellSeconds, touching, dtSeconds);
    contactLatched = contactDwellSeconds >= config.settleTimeSeconds();
  }

  /**
   * Builds a WPILib command that gently applies {@code config.homingVoltage()} toward the hard stop
   * (bypassing software limits), waits until contact stays steady for {@code settleTimeSeconds},
   * stops the motor, and resets the position to {@code config.homedPositionUnits()} if not
   * interrupted.
   *
   * @param owner subsystem required by the command
   * @param voltageConsumer callback sending homing voltage (ignoring software limits)
   * @param resetPositionUserUnits callback setting the known hard-stop position (m or deg)
   * @return ready-to-schedule homing {@link Command}
   * @throws IllegalStateException if no {@link HomingConfig} was configured on this mechanism
   */
  Command createHomeCommand(
      Subsystem owner, DoubleConsumer voltageConsumer, DoubleConsumer resetPositionUserUnits) {
    Objects.requireNonNull(owner, "owner");
    Objects.requireNonNull(voltageConsumer, "voltageConsumer");
    Objects.requireNonNull(resetPositionUserUnits, "resetPositionUserUnits");
    if (config == null) {
      throw new IllegalStateException("Cannot run homeCommand() without configuring HomingConfig");
    }
    return Commands.startRun(
            () -> {
              homed = false;
              contactDwellSeconds = 0.0;
              contactLatched = false;
            },
            () -> voltageConsumer.accept(config.homingVoltage()),
            owner)
        .until(() -> contactLatched)
        .finallyDo(interrupted -> {
          voltageConsumer.accept(0.0);
          if (!interrupted) {
            resetPositionUserUnits.accept(config.homedPositionUnits());
            homed = true;
          }
        });
  }
}
