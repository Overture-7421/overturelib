// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Deprecated non-requiring teleop gyro yaw-rate damping assist command.
 *
 * <p>Gyro yaw-rate damping is now built directly into {@link SwerveChassis}'s 100 Hz control loop
 * and enabled by default during teleop. When constructed with default settings on a chassis that
 * already has built-in yaw-rate damping enabled, this command acts as a non-doubling compatibility
 * shim that mirrors the chassis's built-in damping status.
 *
 * @deprecated Configure or disable built-in yaw-rate damping via {@link
 *     SwerveChassisConfig.Builder#yawRateDamping(HeadingHoldMath.Config)} or {@link
 *     SwerveChassisConfig.Builder#disableYawRateDamping()} and remove {@code maintainHeading}
 *     bindings from robot code.
 */
@Deprecated
public final class MaintainHeadingCommand extends Command {
  private static final double kExternalOmegaOverrideRadPerSec = 0.02;

  private final SwerveChassis chassis;
  private final DoubleSupplier rotationInput;
  private final HeadingHoldMath.Config config;
  private final BooleanSupplier enabledSupplier;
  private final boolean customConfig;

  private volatile boolean dampingActive;
  private volatile double filteredOmegaRadPerSec;
  private volatile double lastDampingOmegaRadPerSec;

  /**
   * Creates a deprecated gyro yaw-rate damping compatibility command with default thresholds.
   *
   * @param chassis target swerve chassis
   * @param rotationInput supplier returning the driver's raw rotation input (stick axis or rad/s)
   */
  public MaintainHeadingCommand(SwerveChassis chassis, DoubleSupplier rotationInput) {
    this(chassis, rotationInput, HeadingHoldMath.Config.defaults(), RobotState::isEnabled, false);
  }

  /**
   * Creates a deprecated gyro yaw-rate damping command with custom {@link HeadingHoldMath.Config}.
   *
   * @param chassis target swerve chassis
   * @param rotationInput supplier returning the driver's rotation input
   * @param config deadband, damping gain, and saturation configuration
   */
  public MaintainHeadingCommand(
      SwerveChassis chassis, DoubleSupplier rotationInput, HeadingHoldMath.Config config) {
    this(chassis, rotationInput, config, RobotState::isEnabled, true);
  }

  /** Package-private constructor injecting enabled status for deterministic unit tests. */
  MaintainHeadingCommand(
      SwerveChassis chassis,
      DoubleSupplier rotationInput,
      HeadingHoldMath.Config config,
      BooleanSupplier enabledSupplier) {
    this(chassis, rotationInput, config, enabledSupplier, true);
  }

  /** Internal constructor tracking whether a custom config overrides built-in chassis damping. */
  private MaintainHeadingCommand(
      SwerveChassis chassis,
      DoubleSupplier rotationInput,
      HeadingHoldMath.Config config,
      BooleanSupplier enabledSupplier,
      boolean customConfig) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    this.rotationInput = Objects.requireNonNull(rotationInput, "rotationInput");
    this.config = Objects.requireNonNull(config, "config");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
    this.customConfig = customConfig;
  }

  @Override
  public void initialize() {
    dampingActive = false;
    filteredOmegaRadPerSec = 0.0;
    lastDampingOmegaRadPerSec = 0.0;
  }

  @Override
  public void execute() {
    if (!customConfig && chassis.isBuiltInYawRateDampingEnabled()) {
      dampingActive = chassis.isYawRateDampingActive();
      lastDampingOmegaRadPerSec = chassis.getLastYawRateDampingOmegaRadPerSec();
      return;
    }
    double input = rotationInput.getAsDouble();
    boolean enabled = enabledSupplier.getAsBoolean();
    chassis.addSpeedModifier((desired, state) -> applyDamping(desired, state, enabled, input));
  }

  @Override
  public void end(boolean interrupted) {
    dampingActive = false;
    filteredOmegaRadPerSec = 0.0;
    lastDampingOmegaRadPerSec = 0.0;
    logState();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns whether gyro yaw-rate damping is currently armed (rotation stick neutral and no
   * external aiming modifier overriding {@code desired.omegaRadiansPerSecond}).
   *
   * @return {@code true} while yaw-rate damping is active
   */
  public boolean isActive() {
    return dampingActive;
  }

  /**
   * Returns the most recent corrective angular velocity commanded by yaw-rate damping, in rad/s.
   *
   * @return corrective angular velocity in rad/s ({@code 0.0} when inactive or within deadband)
   */
  public double getLastDampingOmegaRadPerSec() {
    return lastDampingOmegaRadPerSec;
  }

  /** Evaluates gyro yaw-rate damping inside the chassis flush phase and writes omega when armed. */
  private void applyDamping(
      edu.wpi.first.math.kinematics.ChassisSpeeds desired,
      ChassisState state,
      boolean enabled,
      double input) {
    boolean externallyCommanded =
        Math.abs(desired.omegaRadiansPerSecond) > kExternalOmegaOverrideRadPerSec;
    boolean active = enabled && !externallyCommanded;
    HeadingHoldMath.Result result =
        HeadingHoldMath.step(
            filteredOmegaRadPerSec,
            active,
            input,
            chassis.measuredYawRateRadPerSec(state),
            state.dtSeconds(),
            config);
    dampingActive = result.active();
    filteredOmegaRadPerSec = result.filteredOmegaRadPerSec();
    lastDampingOmegaRadPerSec = result.dampingOmegaRadPerSec();
    if (result.dampingOmegaRadPerSec() != 0.0) {
      desired.omegaRadiansPerSecond = result.dampingOmegaRadPerSec();
    }
    logState();
  }

  /** Publishes yaw-rate damping status and corrective angular velocity through {@link Logging}. */
  private void logState() {
    Logging.logBoolean(
        "/Swerve/MaintainHeading/Active", dampingActive, Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/MaintainHeading/DampingOmegaRadPerSec",
        lastDampingOmegaRadPerSec,
        "rad/s",
        Logging.Destination.LOG_ONLY);
  }
}
