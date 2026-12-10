// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

/**
 * Shared deep positional-axis base subsystem beneath {@link BaseMechanism}, extended by {@link
 * ElevatorMechanism}, {@link ArmMechanism}, and {@link TurretMechanism}.
 *
 * <p>Concentrates every positional-mechanism lifecycle invariant in one place: single-read startup
 * sensor seeding, live operator trim offsets, range clamping, hard-stop homing contact detection
 * and closed-loop lockout, and non-blocking Dynamic Motion Magic slow-profile scaling.
 */
public abstract class PositionalMechanism extends BaseMechanism {
  private final HomingConfig homingConfig;
  private boolean homed;
  private double contactDwellSeconds = 0.0;
  private boolean contactLatched = false;

  /** Active closed-loop target position in subclass user units (meters or degrees). */
  protected double targetUserUnits;

  /** Live operator trim offset applied to future targets, in subclass user units. */
  protected double manualOffsetUserUnits = 0.0;

  /**
   * Initializes shared positional state, performs optional pre-read startup sensor seeding, and
   * seeds the initial target from the single initial sensor snapshot.
   *
   * @param motorConfig resolved mechanism motor configuration
   * @param io hardware or in-memory fake mechanism IO
   * @param clockSeconds robot clock supplier in seconds
   * @param enabledSupplier supplier returning {@code true} while the robot is enabled
   * @param homingConfig optional hard-stop homing configuration (nullable)
   * @param initialSeedMechanismUnits optional boot seed in mechanism units ({@code NaN} for none)
   */
  protected PositionalMechanism(
      MechanismMotorConfig motorConfig,
      MechanismIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      HomingConfig homingConfig,
      double initialSeedMechanismUnits) {
    super(motorConfig, io, clockSeconds, enabledSupplier, initialSeedMechanismUnits);
    this.homingConfig = homingConfig;
    this.homed = homingConfig == null || !homingConfig.requireHomingBeforeClosedLoop();
  }

  /**
   * Computes the initial boot seed in mechanism units when no absolute encoder is wired, or {@link
   * Double#NaN} when seeding should be skipped.
   *
   * @param motorConfig resolved motor configuration
   * @param startingUserUnits configured boot position in user units ({@code NaN} if unset)
   * @param minUserUnits lower travel limit in user units
   * @param maxUserUnits upper travel limit in user units
   * @param bounded {@code true} to clamp {@code startingUserUnits} inside travel limits
   * @param toMechanismUnits converter from user units to mechanism units
   * @return initial seed in mechanism units, or {@code NaN} if no boot seed applies
   */
  protected static double resolveInitialSeedMechanismUnits(
      MechanismMotorConfig motorConfig,
      double startingUserUnits,
      double minUserUnits,
      double maxUserUnits,
      boolean bounded,
      DoubleUnaryOperator toMechanismUnits) {
    if (!Double.isFinite(startingUserUnits) || motorConfig.absoluteEncoder() != null) {
      return Double.NaN;
    }
    double clamped =
        bounded
            ? MechanismMath.clamp(startingUserUnits, minUserUnits, maxUserUnits)
            : startingUserUnits;
    return toMechanismUnits.applyAsDouble(clamped);
  }

  /**
   * Converts a position or velocity from subclass user units (meters or degrees) into mechanism
   * units (meters or rotations) expected by {@link MechanismIO}.
   *
   * @param userUnits value in subclass user units
   * @return value in mechanism units
   */
  protected abstract double toMechanismUnits(double userUnits);

  /**
   * Converts a position or velocity from mechanism units (meters or rotations) back into subclass
   * user units (meters or degrees).
   *
   * @param mechanismUnits value in mechanism units
   * @return value in subclass user units
   */
  protected abstract double fromMechanismUnits(double mechanismUnits);

  /**
   * Clamps a position in subclass user units to this axis's travel limits (or passes through for
   * continuous axes).
   *
   * @param userUnits raw position in user units
   * @return clamped position in user units
   */
  protected abstract double clampUserUnits(double userUnits);

  /**
   * Initializes {@link #targetUserUnits} from the initial sensor snapshot after subclass config
   * fields are assigned.
   */
  protected final void initializeTargetFromSensor() {
    this.targetUserUnits = clampUserUnits(getPositionUserUnits());
  }

  /**
   * Returns {@code true} if this mechanism's zero position is trusted (always {@code true} unless
   * {@link HomingConfig} requires homing before closed-loop motion).
   *
   * @return {@code true} when homed
   */
  public final boolean isHomed() {
    return homed;
  }

  /** Resets any live operator trim offset back to {@code 0.0}. */
  public final void clearOffset() {
    manualOffsetUserUnits = 0.0;
  }

  /**
   * Returns a command that runs <em>hard-stop homing</em>: gently pushes the mechanism into its
   * physical stop (temporarily ignoring soft limits), waits until contact settles, stops the motor,
   * resets position to {@code homedPositionUnits}, and marks the mechanism homed.
   *
   * @return hard-stop homing command requiring this subsystem
   * @throws IllegalStateException if no {@link HomingConfig} was configured on this mechanism
   */
  public final Command homeCommand() {
    if (homingConfig == null) {
      throw new IllegalStateException("Cannot run homeCommand() without configuring HomingConfig");
    }
    return Commands.startRun(
            () -> {
              homed = false;
              contactDwellSeconds = 0.0;
              contactLatched = false;
            },
            () -> io.setVoltageIgnoringSoftLimits(homingConfig.homingVoltage()),
            this)
        .until(() -> contactLatched)
        .finallyDo(
            interrupted -> {
              io.setVoltage(0.0);
              if (!interrupted) {
                resetPositionUserUnits(homingConfig.homedPositionUnits());
              }
            });
  }

  /**
   * Returns {@code true} when closed-loop position commands are permitted (either homed or pre-home
   * lockout is disabled).
   *
   * @return {@code true} when closed-loop commands may run
   */
  protected final boolean isClosedLoopAllowed() {
    return homingConfig == null || !homingConfig.requireHomingBeforeClosedLoop() || homed;
  }

  /** Marks this mechanism as homed (used after manual reset or absolute encoder reseeding). */
  protected final void markHomed() {
    homed = true;
  }

  /**
   * Returns the current measured position converted into subclass user units.
   *
   * @return measured position in user units
   */
  protected final double getPositionUserUnits() {
    return fromMechanismUnits(inputs.positionMechanismUnits);
  }

  /**
   * Returns the current measured velocity converted into subclass user units per second.
   *
   * @return measured velocity in user units per second
   */
  protected final double getVelocityUserUnitsPerSec() {
    return fromMechanismUnits(inputs.velocityMechanismUnitsPerSec);
  }

  /**
   * Adds a finite incremental trim offset to future setpoints.
   *
   * @param deltaUserUnits incremental offset in user units
   */
  protected final void addOffsetUserUnits(double deltaUserUnits) {
    if (Double.isFinite(deltaUserUnits)) {
      manualOffsetUserUnits += deltaUserUnits;
    }
  }

  /**
   * Resets the sensor to {@code userUnits} (clamped to travel limits), updates the cached sensor
   * snapshot and active target, and marks the mechanism homed.
   *
   * @param userUnits known physical position right now, in user units
   */
  protected final void resetPositionUserUnits(double userUnits) {
    if (!Double.isFinite(userUnits)) {
      return;
    }
    double clamped = clampUserUnits(userUnits);
    double mechUnits = toMechanismUnits(clamped);
    io.setSensorPosition(mechUnits);
    inputs.positionMechanismUnits = mechUnits;
    targetUserUnits = clamped;
    homed = true;
  }

  /**
   * Clamps {@code userUnits + manualOffsetUserUnits}, records it as the active target, and sends a
   * Motion Magic position command if closed-loop control is allowed.
   *
   * @param userUnits desired target in user units
   * @param arbitraryFeedForwardVolts extra feedforward voltage added on top of Motion Magic
   */
  protected final void commandMotionMagicTarget(
      double userUnits, double arbitraryFeedForwardVolts) {
    if (!Double.isFinite(userUnits)) {
      return;
    }
    targetUserUnits = clampUserUnits(userUnits + manualOffsetUserUnits);
    if (!isClosedLoopAllowed()) {
      return;
    }
    double safeFf = Double.isFinite(arbitraryFeedForwardVolts) ? arbitraryFeedForwardVolts : 0.0;
    io.setMotionMagicPosition(toMechanismUnits(targetUserUnits), safeFf);
  }

  /**
   * Clamps {@code userUnits + manualOffsetUserUnits}, records it as the active target, and sends a
   * scaled Dynamic Motion Magic position command without blocking CAN config writes.
   *
   * @param userUnits desired target in user units
   * @param velocityScale multiplier applied to configured cruise velocity
   * @param accelerationScale multiplier applied to configured acceleration
   * @param arbitraryFeedForwardVolts extra feedforward voltage
   */
  protected final void commandDynamicMotionMagicSlow(
      double userUnits,
      double velocityScale,
      double accelerationScale,
      double arbitraryFeedForwardVolts) {
    if (!Double.isFinite(userUnits)) {
      return;
    }
    targetUserUnits = clampUserUnits(userUnits + manualOffsetUserUnits);
    if (!isClosedLoopAllowed()) {
      return;
    }
    double vScale = Double.isFinite(velocityScale) ? Math.max(0.0, velocityScale) : 1.0;
    double aScale = Double.isFinite(accelerationScale) ? Math.max(0.0, accelerationScale) : 1.0;
    double cruise = Math.max(0.01, motorConfig.motionMagicCruiseVelocity() * vScale);
    double accel = Math.max(0.01, motorConfig.motionMagicAcceleration() * aScale);
    double safeFf = Double.isFinite(arbitraryFeedForwardVolts) ? arbitraryFeedForwardVolts : 0.0;
    io.setDynamicMotionMagicPosition(
        toMechanismUnits(targetUserUnits), cruise, accel, motorConfig.motionMagicJerk(), safeFf);
  }

  /**
   * Subclass periodic hook invoked after shared homing contact debounce updates on every tick.
   *
   * @param dtSeconds elapsed loop period in seconds
   * @param timestampSeconds current robot clock timestamp in seconds
   */
  protected void onPositionalPeriodic(double dtSeconds, double timestampSeconds) {}

  @Override
  protected final void onPeriodic(double dtSeconds, double timestampSeconds) {
    updateHomingContact(dtSeconds);
    onPositionalPeriodic(dtSeconds, timestampSeconds);
  }

  /** Updates hard-stop contact debounce timer from current velocity and peak stator current. */
  private void updateHomingContact(double dtSeconds) {
    if (homingConfig == null) {
      contactDwellSeconds = 0.0;
      contactLatched = false;
      return;
    }
    boolean touching =
        MechanismMath.isHomingContactDetected(
            getVelocityUserUnitsPerSec(),
            getMaxStatorCurrentAmps(),
            homingConfig.velocityThresholdUnitsPerSec(),
            homingConfig.minStatorCurrentAmps());
    contactDwellSeconds =
        MechanismMath.updateDwellSeconds(contactDwellSeconds, touching, dtSeconds);
    contactLatched = contactDwellSeconds >= homingConfig.settleTimeSeconds();
  }
}
