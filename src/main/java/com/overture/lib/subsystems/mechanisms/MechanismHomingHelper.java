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
 * Package-private hard-stop homing helper shared by {@link ElevatorMechanism}, {@link
 * ArmMechanism}, and {@link TurretMechanism}.
 *
 * <p>Tracks whether the mechanism has been homed, checks whether closed-loop commands should wait
 * for homing, and constructs a debounced hard-stop homing command that zeroes the sensor on clean
 * completion.
 */
final class MechanismHomingHelper {
  private final HomingConfig config;
  private boolean homed;
  private double contactDwellSeconds = 0.0;
  private boolean contactLatched = false;

  /**
   * Creates a homing helper for optional {@code config}. When {@code config} is {@code null} or
   * {@code requireHomingBeforeClosedLoop} is {@code false}, the mechanism starts ready for closed
   * loop.
   *
   * @param config optional hard-stop homing configuration (nullable)
   */
  MechanismHomingHelper(HomingConfig config) {
    this.config = config;
    this.homed = config == null || !config.requireHomingBeforeClosedLoop();
  }

  /**
   * Returns whether this mechanism has been homed (or does not require homing).
   *
   * @return {@code true} when homed
   */
  boolean isHomed() {
    return homed;
  }

  /**
   * Marks this mechanism as homed (for example after {@code resetPosition} or absolute seeding).
   */
  void markHomed() {
    homed = true;
  }

  /**
   * Returns {@code true} when closed-loop position control is permitted.
   *
   * @return {@code true} when homed or when homing is not required before closed loop
   */
  boolean isClosedLoopAllowed() {
    return config == null || !config.requireHomingBeforeClosedLoop() || homed;
  }

  /**
   * Advances contact dwell tracking each periodic tick using user-unit velocity (m/s or deg/s).
   *
   * @param velocityUserUnitsPerSec measured velocity in m/s or deg/s
   * @param maxStatorCurrentAmps peak stator current across motors, in amps
   * @param dtSeconds elapsed loop period in seconds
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
   * Builds a command that drives the mechanism gently into its hard stop at {@code
   * config.homingVoltage()}, waits until contact settles, stops output, and invokes {@code
   * resetPositionUserUnits} with {@code config.homedPositionUnits()} on clean completion.
   *
   * @param owner subsystem required by the command
   * @param voltageConsumer callback commanding open-loop volts
   * @param resetPositionUserUnits callback zeroing the mechanism position in user units (m or deg)
   * @return homing {@link Command}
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
