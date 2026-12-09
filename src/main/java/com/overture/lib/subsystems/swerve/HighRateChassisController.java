// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;

/**
 * Functional callback executed at high rate (default 100 Hz) inside {@link SwerveChassis}'s inner
 * control loop against fresh 200/250 Hz odometry poses.
 *
 * <p>Implement this interface for custom trajectory followers (such as PathPlanner, Choreo, or
 * BLine high-rate loops) or precision pose controllers, and schedule it via {@link
 * SwerveChassis#followHighRate(HighRateChassisController)}. Implementations are invoked from both
 * the 50 Hz main flush and the 100 Hz {@code Notifier} thread under the chassis control lock, so
 * they must be fast, non-blocking, and free of main-thread-only scheduler calls.
 */
@FunctionalInterface
public interface HighRateChassisController {
  /**
   * Combined robot-relative velocity and optional force feedforward output from one high-rate
   * controller evaluation.
   *
   * @param speeds desired robot-relative chassis velocities (m/s, rad/s)
   * @param forces optional robot-relative chassis or per-wheel force feedforward (non-null)
   */
  record ControlOutput(ChassisSpeeds speeds, ChassisForces forces) {
    /**
     * Validates non-null velocity and force payloads.
     *
     * @param speeds desired robot-relative chassis speeds
     * @param forces optional robot-relative force feedforward
     */
    public ControlOutput {
      Objects.requireNonNull(speeds, "speeds");
      Objects.requireNonNull(forces, "forces");
    }

    /**
     * Builds a velocity-only {@code ControlOutput} with zero external force feedforward.
     *
     * @param speeds desired robot-relative chassis velocities
     * @return velocity-only control output
     */
    public static ControlOutput of(ChassisSpeeds speeds) {
      return new ControlOutput(speeds, ChassisForces.ZERO);
    }

    /**
     * Builds a {@code ControlOutput} combining robot-relative velocities and wheel/chassis force
     * feedforward.
     *
     * @param speeds desired robot-relative chassis velocities
     * @param forces robot-relative chassis or per-wheel force feedforward (nullable -> ZERO)
     * @return velocity-plus-force control output
     */
    public static ControlOutput of(ChassisSpeeds speeds, ChassisForces forces) {
      return new ControlOutput(speeds, forces != null ? forces : ChassisForces.ZERO);
    }
  }

  /**
   * Computes robot-relative target speeds and optional force feedforward for the latest high-rate
   * {@link ChassisState}.
   *
   * @param state fresh chassis pose, speeds, accelerations, loop dt, and timestamp
   * @return desired robot-relative speeds and optional forces for this inner tick
   */
  ControlOutput calculate(ChassisState state);
}
