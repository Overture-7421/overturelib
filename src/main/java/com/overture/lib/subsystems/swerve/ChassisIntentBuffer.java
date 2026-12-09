// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Package-private in-memory intent buffer and resolver owned solely by {@link ChassisControlLoop}.
 *
 * <p>Collects self-expiring per-loop speeds, forces, X-mode requests, off-center pivots, and {@link
 * SpeedModifier}s during the 50 Hz command phase, snapshots them immutably for 100 Hz inner ticks,
 * enforces intent watchdog expiry and cadence guards, and resolves desired robot-relative outputs.
 */
final class ChassisIntentBuffer {
  /** Watchdog duration after which an unrefreshed 50 Hz intent expires, in seconds. */
  static final double kIntentTimeoutSeconds = 0.06;

  private static final double kMinIntervalFraction = 0.55;
  private static final Translation2d kOrigin = new Translation2d();

  /** Immutable snapshot of the latest 50 Hz command intent handed off to the 100 Hz inner loop. */
  record ControlIntent(
      ChassisSpeeds desiredSpeeds,
      ChassisForces forces,
      boolean xMode,
      Translation2d centerOfRotation,
      List<SpeedModifier> modifiers,
      HighRateChassisController highRateController,
      double expiresAtSec) {}

  private final double highRateHz;
  private final double minMidTickIntervalSec;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);

  private ChassisSpeeds pendingSpeeds = new ChassisSpeeds();
  private ChassisForces pendingForces = ChassisForces.ZERO;
  private boolean pendingXMode = false;
  private Translation2d pendingCenterOfRotation = kOrigin;
  private volatile HighRateChassisController activeHighRateController = null;
  private volatile ControlIntent latestIntent = null;

  /** Creates an intent buffer configured for inner-loop cadence {@code controlLoopHz}. */
  ChassisIntentBuffer(double controlLoopHz) {
    this.highRateHz =
        MathUtil.clamp(
            Double.isFinite(controlLoopHz) ? controlLoopHz : ChassisControlLoop.kDefaultHighRateHz,
            50.0,
            250.0);
    this.minMidTickIntervalSec = kMinIntervalFraction / this.highRateHz;
  }

  /** Returns the sanitized high-rate inner-loop frequency, in Hz. */
  double highRateHz() {
    return highRateHz;
  }

  /** Records desired robot-relative speeds and optional force feedforward for this tick only. */
  void setTargetSpeeds(ChassisSpeeds speeds, ChassisForces forces) {
    pendingSpeeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
    pendingForces = forces != null ? forces : ChassisForces.ZERO;
  }

  /** Requests defensive X-mode wheel lock for this tick only. */
  void requestXMode() {
    pendingXMode = true;
  }

  /** Registers a self-expiring {@link SpeedModifier} for this tick. */
  void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  /** Sets the off-center pivot point for this tick only. */
  void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    pendingCenterOfRotation =
        Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
  }

  /** Installs or clears an active high-rate inner-loop controller callback. */
  void setHighRateController(HighRateChassisController controller) {
    activeHighRateController = controller;
  }

  /** Captures an immutable {@link ControlIntent} snapshot valid until the watchdog deadline. */
  ControlIntent snapshot(double nowSeconds) {
    return new ControlIntent(
        new ChassisSpeeds(
            pendingSpeeds.vxMetersPerSecond,
            pendingSpeeds.vyMetersPerSecond,
            pendingSpeeds.omegaRadiansPerSecond),
        pendingForces,
        pendingXMode,
        pendingCenterOfRotation,
        pendingModifiers.isEmpty() ? List.of() : List.copyOf(pendingModifiers),
        activeHighRateController,
        nowSeconds + kIntentTimeoutSeconds);
  }

  /** Publishes {@code intent} for upcoming high-rate inner ticks, or clears when {@code null}. */
  void publishLatest(ControlIntent intent) {
    latestIntent = intent;
  }

  /** Clears any latched high-rate intent (for example on disable, SysId, or teardown). */
  void clearLatest() {
    latestIntent = null;
  }

  /** Clears self-expiring per-loop pending fields after the 50 Hz flush completes. */
  void clearPending() {
    pendingSpeeds = new ChassisSpeeds();
    pendingForces = ChassisForces.ZERO;
    pendingXMode = false;
    pendingCenterOfRotation = kOrigin;
    pendingModifiers.clear();
  }

  /** Returns the active intent if unexpired at {@code nowSeconds}, else {@code null}. */
  ControlIntent activeIntentAt(double nowSeconds) {
    ControlIntent intent = latestIntent;
    if (intent == null || !Double.isFinite(nowSeconds) || nowSeconds > intent.expiresAtSec()) {
      return null;
    }
    return intent;
  }

  /** Returns {@code true} when enough time elapsed since {@code lastStepSec} to run a mid-tick. */
  boolean shouldRunMidTick(double nowSeconds, double lastStepSec) {
    if (!Double.isFinite(nowSeconds)) {
      return false;
    }
    if (!Double.isFinite(lastStepSec)) {
      return true;
    }
    return (nowSeconds - lastStepSec) >= minMidTickIntervalSec;
  }

  /**
   * Evaluates active {@link HighRateChassisController}, {@link SpeedModifier}s, and pivot frame.
   */
  static HighRateChassisController.ControlOutput resolveStepOutput(
      ChassisState state, ControlIntent intent) {
    ChassisSpeeds desired;
    ChassisForces forces = intent.forces();
    if (intent.highRateController() != null) {
      HighRateChassisController.ControlOutput out = intent.highRateController().calculate(state);
      desired =
          new ChassisSpeeds(
              out.speeds().vxMetersPerSecond,
              out.speeds().vyMetersPerSecond,
              out.speeds().omegaRadiansPerSecond);
      forces = out.forces();
    } else {
      desired =
          new ChassisSpeeds(
              intent.desiredSpeeds().vxMetersPerSecond,
              intent.desiredSpeeds().vyMetersPerSecond,
              intent.desiredSpeeds().omegaRadiansPerSecond);
    }
    List<SpeedModifier> mods = intent.modifiers();
    for (int i = 0; i < mods.size(); i++) {
      mods.get(i).apply(desired, state);
    }
    Translation2d cor = intent.centerOfRotation();
    if (cor.getNorm() > 1e-6) {
      desired = ChassisFrameMath.toChassisCenterSpeeds(desired, cor);
    }
    return HighRateChassisController.ControlOutput.of(desired, forces);
  }
}
