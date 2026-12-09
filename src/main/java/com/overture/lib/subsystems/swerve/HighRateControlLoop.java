// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Notifier;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Package-private 100 Hz inner swerve control loop inspired by Team 254's high-rate {@link
 * Notifier} controller.
 *
 * <p>Holds an immutable {@link ControlIntent} snapshot published by the 50 Hz {@code
 * CommandScheduler} flush and invokes a registered inner-tick step callback on a sim-time-aware HAL
 * {@link Notifier} so {@code DrivetrainDynamics}, active {@link SpeedModifier}s, and {@link
 * HighRateChassisController}s run at 100 Hz against fresh 200/250 Hz odometry samples.
 */
final class HighRateControlLoop implements AutoCloseable {
  /** Default inner swerve control frequency, in Hz. */
  static final double kDefaultRateHz = 100.0;

  /** Watchdog duration after which an unrefreshed 50 Hz intent expires, in seconds. */
  static final double kIntentTimeoutSeconds = 0.06;

  private static final double kMinIntervalFraction = 0.55;

  /**
   * Immutable snapshot of the latest 50 Hz command intent handed off atomically to the inner loop.
   *
   * @param desiredSpeeds robot-relative speeds requested by the 50 Hz command
   * @param forces robot-relative force feedforward requested by the 50 Hz command
   * @param xMode {@code true} if X-mode wheel lock was requested
   * @param centerOfRotation active robot-frame pivot point, in meters
   * @param modifiers immutable snapshot of active {@link SpeedModifier}s
   * @param highRateController optional high-rate pose/trajectory controller (nullable)
   * @param expiresAtSec monotonic timestamp after which this intent expires, in seconds
   */
  record ControlIntent(
      ChassisSpeeds desiredSpeeds,
      ChassisForces forces,
      boolean xMode,
      Translation2d centerOfRotation,
      List<SpeedModifier> modifiers,
      HighRateChassisController highRateController,
      double expiresAtSec) {}

  private final double rateHz;
  private final double minStepIntervalSec;
  private final Runnable tickCallback;
  private final AtomicBoolean running = new AtomicBoolean(false);

  private volatile ControlIntent latestIntent;
  private Notifier notifier;

  /**
   * Creates an unstarted high-rate control loop.
   *
   * @param rateHz target inner control loop frequency, in Hz ({@code <= 50} disables extra ticks)
   * @param tickCallback thread-safe callback invoked on each inner control tick
   */
  HighRateControlLoop(double rateHz, Runnable tickCallback) {
    this.rateHz = MathUtil.clamp(Double.isFinite(rateHz) ? rateHz : kDefaultRateHz, 50.0, 250.0);
    this.minStepIntervalSec = kMinIntervalFraction / this.rateHz;
    this.tickCallback = Objects.requireNonNull(tickCallback, "tickCallback");
  }

  /** Starts the HAL {@link Notifier} when {@link #rateHz} exceeds the 50 Hz main loop rate. */
  void start() {
    if (rateHz <= 50.0 + 1e-6 || !running.compareAndSet(false, true)) {
      return;
    }
    notifier = new Notifier(this::onTick);
    notifier.setName("OvertureSwerveControl100Hz");
    notifier.startPeriodic(1.0 / rateHz);
  }

  /** Publishes the latest 50 Hz {@link ControlIntent} snapshot for upcoming inner ticks. */
  void publishIntent(ControlIntent intent) {
    latestIntent = intent;
  }

  /** Clears any latched intent (for example on disable or teardown). */
  void clearIntent() {
    latestIntent = null;
  }

  /**
   * Returns the active intent if present and unexpired at {@code nowSeconds}, else {@code null}.
   */
  ControlIntent activeIntentAt(double nowSeconds) {
    ControlIntent intent = latestIntent;
    if (intent == null || !Double.isFinite(nowSeconds) || nowSeconds > intent.expiresAtSec()) {
      return null;
    }
    return intent;
  }

  /**
   * Returns {@code true} when enough time has elapsed since {@code lastStepSec} that running a
   * mid-tick will not collide with or double-step the 50 Hz main flush.
   *
   * @param nowSeconds current monotonic timestamp, in seconds
   * @param lastStepSec timestamp of the previous control dispatch, in seconds
   * @return {@code true} if an inner control step should execute now
   */
  boolean shouldRunMidTick(double nowSeconds, double lastStepSec) {
    if (!Double.isFinite(nowSeconds)) {
      return false;
    }
    if (!Double.isFinite(lastStepSec)) {
      return true;
    }
    return (nowSeconds - lastStepSec) >= minStepIntervalSec;
  }

  /** Returns the configured inner control loop frequency, in Hz. */
  double getRateHz() {
    return rateHz;
  }

  /**
   * Resolves the desired robot-relative speeds and forces from {@code intent}, applying any active
   * {@link HighRateChassisController}, {@link SpeedModifier}s, and off-center pivot conversion.
   *
   * @param state fresh chassis state for this control step
   * @param intent active 50 Hz intent snapshot
   * @return resolved robot-relative speeds and force feedforward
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

  /** Stops and closes the underlying HAL {@link Notifier}. */
  @Override
  public void close() {
    running.set(false);
    latestIntent = null;
    if (notifier != null) {
      notifier.stop();
      notifier.close();
      notifier = null;
    }
  }

  /** Invokes {@link #tickCallback} while active. */
  private void onTick() {
    if (running.get()) {
      tickCallback.run();
    }
  }
}
