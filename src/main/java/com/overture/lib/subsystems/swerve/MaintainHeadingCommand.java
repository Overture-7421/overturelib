// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Non-requiring teleop heading-hold assist command inspired by Team 254's drive assist.
 *
 * <p>Layers a self-expiring {@link SpeedModifier} onto {@link SwerveChassis} without requiring the
 * chassis subsystem. Once the driver releases the rotation stick and the robot's yaw rate settles
 * below the configured threshold (default 10 deg/s for 0.25 s), the current field heading is
 * latched and actively held via {@link SwerveChassis#calculateHeadingOmega} to resist defender
 * pushes and asymmetric wheel drag. Automatically yields whenever the driver touches the rotation
 * stick or another higher-priority aiming modifier commands non-zero {@code
 * desired.omegaRadiansPerSecond}.
 */
public final class MaintainHeadingCommand extends Command {
  private static final double kExternalOmegaOverrideRadPerSec = 0.02;

  private final SwerveChassis chassis;
  private final DoubleSupplier rotationInput;
  private final HeadingHoldMath.Config config;
  private final BooleanSupplier enabledSupplier;

  private volatile HeadingHoldMath.State holdState =
      HeadingHoldMath.State.unlatched(Rotation2d.kZero);

  /**
   * Creates a maintain-heading assist command with default settle thresholds (0.05 deadband, 10
   * deg/s settle rate, 0.25 s dwell). Prefer {@link SwerveChassis#maintainHeading(DoubleSupplier)}
   * in robot code.
   *
   * @param chassis target swerve chassis
   * @param rotationInput supplier returning the driver's raw rotation input (stick axis or rad/s)
   */
  public MaintainHeadingCommand(SwerveChassis chassis, DoubleSupplier rotationInput) {
    this(chassis, rotationInput, HeadingHoldMath.Config.defaults(), RobotState::isEnabled);
  }

  /**
   * Creates a maintain-heading assist command with custom {@link HeadingHoldMath.Config}. Prefer
   * {@link SwerveChassis#maintainHeading(DoubleSupplier, HeadingHoldMath.Config)} in robot code.
   *
   * @param chassis target swerve chassis
   * @param rotationInput supplier returning the driver's rotation input
   * @param config deadband and settle-time configuration
   */
  public MaintainHeadingCommand(
      SwerveChassis chassis, DoubleSupplier rotationInput, HeadingHoldMath.Config config) {
    this(chassis, rotationInput, config, RobotState::isEnabled);
  }

  /** Package-private constructor injecting enabled status for deterministic unit tests. */
  MaintainHeadingCommand(
      SwerveChassis chassis,
      DoubleSupplier rotationInput,
      HeadingHoldMath.Config config,
      BooleanSupplier enabledSupplier) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    this.rotationInput = Objects.requireNonNull(rotationInput, "rotationInput");
    this.config = Objects.requireNonNull(config, "config");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
  }

  @Override
  public void initialize() {
    holdState = HeadingHoldMath.State.unlatched(chassis.getEstimatedPose().getRotation());
  }

  @Override
  public void execute() {
    double input = rotationInput.getAsDouble();
    boolean enabled = enabledSupplier.getAsBoolean();
    chassis.addSpeedModifier((desired, state) -> applyHold(desired, state, enabled, input));
  }

  @Override
  public void end(boolean interrupted) {
    holdState = HeadingHoldMath.State.unlatched(chassis.getEstimatedPose().getRotation());
    logState();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns whether heading hold is currently latched and actively correcting heading drift. Use
   * this for dashboard indicators or tests.
   *
   * @return {@code true} while holding the latched heading
   */
  public boolean isHolding() {
    return holdState.holding();
  }

  /**
   * Returns the most recently latched field-relative heading (or current heading when unlatched).
   * Use this for telemetry or debugging heading-hold behavior.
   *
   * @return latched field-relative heading
   */
  public Rotation2d getLatchedHeading() {
    return holdState.latchedHeading();
  }

  /**
   * Evaluates the hold state machine inside the chassis flush phase and writes omega when active.
   */
  private void applyHold(
      edu.wpi.first.math.kinematics.ChassisSpeeds desired,
      ChassisState state,
      boolean enabled,
      double input) {
    boolean externallyCommanded =
        Math.abs(desired.omegaRadiansPerSecond) > kExternalOmegaOverrideRadPerSec;
    boolean active = enabled && !externallyCommanded;
    holdState =
        HeadingHoldMath.step(
            holdState,
            active,
            input,
            state.measuredSpeeds().omegaRadiansPerSecond,
            state.pose().getRotation(),
            state.dtSeconds(),
            config);
    if (holdState.holding()) {
      desired.omegaRadiansPerSecond =
          chassis.calculateHeadingOmega(state, holdState.latchedHeading(), 0.0);
    }
    logState();
  }

  /** Publishes heading-hold latch status and target heading through {@link Logging}. */
  private void logState() {
    Logging.logBoolean(
        "/Swerve/MaintainHeading/Holding", holdState.holding(), Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/MaintainHeading/LatchedHeadingDeg",
        holdState.latchedHeading().getDegrees(),
        "deg",
        Logging.Destination.LOG_ONLY);
  }
}
