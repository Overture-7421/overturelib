// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.List;
import java.util.Objects;

/**
 * Non-requiring driver-assist command for driving cleanly through narrow field corridors (such as
 * trenches, bridges, or under-structure lanes), inspired by 6328's trench assist and generalized
 * for any game year.
 *
 * <p>Layers a self-expiring {@link SpeedModifier} onto {@link SwerveChassis}. Whenever the robot
 * enters any configured {@link FieldCorridor} (or its approach capture zone), the command smoothly
 * centers the robot on the corridor centerline, snaps heading to the aligned passage axis using
 * {@link SwerveChassis#calculateHeadingOmega}, and applies the corridor's optional speed cap while
 * keeping driver forward/reverse control intact. Outside all corridors, driver inputs pass through
 * untouched.
 */
public final class CorridorAssistCommand extends Command {
  private static final double kDefaultLateralKp = 3.5;
  private static final double kDefaultMaxLateralCorrectionMps = 2.0;
  private static final double kHeadingSnapMinBlend = 0.25;

  /**
   * Lateral centering tuning parameters for {@link CorridorAssistCommand}.
   *
   * @param lateralKp proportional centering gain perpendicular to the centerline, in {@code
   *     (m/s)/m}
   * @param maxLateralCorrectionMps maximum centering correction velocity, in m/s
   */
  public record Config(double lateralKp, double maxLateralCorrectionMps) {
    /**
     * Validates that gains and speed caps are finite and non-negative.
     *
     * @param lateralKp centering proportional gain in (m/s)/m
     * @param maxLateralCorrectionMps maximum centering speed in m/s
     */
    public Config {
      if (!Double.isFinite(lateralKp) || lateralKp < 0.0) {
        throw new IllegalArgumentException("lateralKp must be finite and >= 0");
      }
      if (!Double.isFinite(maxLateralCorrectionMps) || maxLateralCorrectionMps < 0.0) {
        throw new IllegalArgumentException("maxLateralCorrectionMps must be finite and >= 0");
      }
    }

    /**
     * Returns the default competition centering parameters ({@code kP = 3.5 (m/s)/m}, max lateral
     * correction {@code 2.0 m/s}).
     *
     * @return default corridor assist configuration
     */
    public static Config defaults() {
      return new Config(kDefaultLateralKp, kDefaultMaxLateralCorrectionMps);
    }
  }

  private final SwerveChassis chassis;
  private final List<FieldCorridor> corridors;
  private final Config config;

  private volatile boolean active = false;
  private volatile double lastLateralErrorMeters = 0.0;

  /**
   * Creates a corridor-assist command covering {@code corridors} with default centering gains.
   * Prefer {@link SwerveChassis#corridorAssist(List)} in robot code.
   *
   * @param chassis target swerve chassis
   * @param corridors one or more field corridors to assist through
   */
  public CorridorAssistCommand(SwerveChassis chassis, List<FieldCorridor> corridors) {
    this(chassis, corridors, Config.defaults());
  }

  /**
   * Creates a corridor-assist command covering {@code corridors} with custom {@link Config}. Prefer
   * {@link SwerveChassis#corridorAssist(List, Config)} in robot code.
   *
   * @param chassis target swerve chassis
   * @param corridors one or more field corridors to assist through
   * @param config lateral centering gain and speed cap
   */
  public CorridorAssistCommand(
      SwerveChassis chassis, List<FieldCorridor> corridors, Config config) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    this.corridors = List.copyOf(Objects.requireNonNull(corridors, "corridors"));
    this.config = Objects.requireNonNull(config, "config");
  }

  @Override
  public void execute() {
    chassis.addSpeedModifier(this::applyCorridorModifier);
  }

  @Override
  public void end(boolean interrupted) {
    active = false;
    lastLateralErrorMeters = 0.0;
    logTelemetry();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns whether corridor assist was active on the most recent control tick. Use this for driver
   * feedback (LEDs, rumble) or mechanism coordination (for example, auto-lowering a hood under a
   * low bar).
   *
   * @return {@code true} while the robot is inside a corridor or its capture margin
   */
  public boolean isAssistActive() {
    return active;
  }

  /**
   * Returns the robot's signed lateral error from the active corridor centerline on the most recent
   * tick (zero when inactive), in meters.
   *
   * @return signed lateral centerline error, in meters
   */
  public double getLateralErrorMeters() {
    return lastLateralErrorMeters;
  }

  /**
   * Selects the highest-weight capturing corridor and applies centering, speed cap, and heading
   * snap.
   */
  private void applyCorridorModifier(ChassisSpeeds desired, ChassisState state) {
    Pose2d pose = state.pose();
    FieldCorridor bestCorridor = null;
    CorridorMath.Projection bestProj = null;

    for (int i = 0; i < corridors.size(); i++) {
      FieldCorridor candidate = corridors.get(i);
      CorridorMath.Projection proj = CorridorMath.project(pose.getTranslation(), candidate);
      if (proj.inZone() && (bestProj == null || proj.blendWeight() > bestProj.blendWeight())) {
        bestCorridor = candidate;
        bestProj = proj;
      }
    }

    if (bestCorridor == null || bestProj == null) {
      active = false;
      lastLateralErrorMeters = 0.0;
      logTelemetry();
      return;
    }

    active = true;
    lastLateralErrorMeters = bestProj.lateralErrorMeters();
    applyVelocityAndHeading(desired, state, bestCorridor, bestProj);
    logTelemetry();
  }

  /** Applies field-frame lateral centering, speed cap, and heading snap to {@code desired}. */
  private void applyVelocityAndHeading(
      ChassisSpeeds desired,
      ChassisState state,
      FieldCorridor corridor,
      CorridorMath.Projection proj) {
    Rotation2d heading = state.pose().getRotation();
    PoseProfileMath.FieldVelocity fieldIn =
        PoseProfileMath.robotToFieldVelocity(
            desired.vxMetersPerSecond, desired.vyMetersPerSecond, heading);
    CorridorMath.AssistedVelocity fieldOut =
        CorridorMath.applyAssistVelocity(
            fieldIn.vxMps(),
            fieldIn.vyMps(),
            proj,
            config.lateralKp(),
            config.maxLateralCorrectionMps(),
            corridor.maxSpeedMps());
    double targetOmega = desired.omegaRadiansPerSecond;
    if (proj.blendWeight() >= kHeadingSnapMinBlend) {
      Rotation2d snap = CorridorMath.selectSnapHeading(heading, corridor);
      targetOmega = chassis.calculateHeadingOmega(state, snap, 0.0);
    }
    ChassisSpeeds robotOut =
        chassis.fieldToRobotRelative(
            new ChassisSpeeds(fieldOut.vxMps(), fieldOut.vyMps(), targetOmega));
    desired.vxMetersPerSecond = robotOut.vxMetersPerSecond;
    desired.vyMetersPerSecond = robotOut.vyMetersPerSecond;
    desired.omegaRadiansPerSecond = robotOut.omegaRadiansPerSecond;
  }

  /** Logs corridor-assist active status and lateral centerline error through {@link Logging}. */
  private void logTelemetry() {
    Logging.logBoolean("/Swerve/CorridorAssist/Active", active, Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/CorridorAssist/LateralErrorMeters",
        lastLateralErrorMeters,
        "m",
        Logging.Destination.LOG_ONLY);
  }
}
