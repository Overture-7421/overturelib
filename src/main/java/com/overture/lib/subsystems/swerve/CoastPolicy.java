// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import java.util.Objects;

/**
 * Pure state machine deciding whether swerve motors should be in Coast or Brake neutral mode,
 * modeled after 6328's disabled auto-coast policy.
 *
 * <p>Guarantees that motors are never commanded to Coast while the robot is enabled, and latches
 * Coast while disabled once entered so pushing the robot in the pit does not re-engage Brake.
 */
final class CoastPolicy {
  /** Maximum planar speed considered stopped for automatic coasting, in m/s. */
  static final double kStopLinearThresholdMps = 0.05;

  /** Maximum angular speed considered stopped for automatic coasting, in rad/s. */
  static final double kStopOmegaThresholdRadPerSec = 0.15;

  /** Continuous standstill dwell required before switching to Coast in AUTOMATIC mode, in s. */
  static final double kCoastDwellSeconds = 0.50;

  private CoastRequest request = CoastRequest.AUTOMATIC;
  private double standstillSeconds = 0.0;
  private boolean coasting = false;

  /** Creates a coast policy defaulting to {@link CoastRequest#AUTOMATIC} in Brake mode. */
  CoastPolicy() {}

  /**
   * Updates the operator coast request.
   *
   * @param request non-null desired disabled neutral-mode policy
   */
  void setRequest(CoastRequest request) {
    this.request = Objects.requireNonNull(request, "request");
  }

  /** Returns the currently active operator coast request. */
  CoastRequest getRequest() {
    return request;
  }

  /** Returns whether the policy currently commands Coast mode ({@code false} = Brake). */
  boolean isCoasting() {
    return coasting;
  }

  /**
   * Advances the coast state machine by one loop period and returns whether Coast mode should be
   * active.
   *
   * @param enabled {@code true} when the robot is enabled (always forces Brake)
   * @param vxMps robot-frame +X velocity, in m/s
   * @param vyMps robot-frame +Y velocity, in m/s
   * @param omegaRadPerSec chassis yaw rate, in rad/s
   * @param dtSeconds elapsed loop period, in seconds
   * @return {@code true} for Coast mode, {@code false} for Brake mode
   */
  boolean update(
      boolean enabled, double vxMps, double vyMps, double omegaRadPerSec, double dtSeconds) {
    if (enabled || request == CoastRequest.ALWAYS_BRAKE) {
      standstillSeconds = 0.0;
      coasting = false;
      return false;
    }
    if (request == CoastRequest.ALWAYS_COAST) {
      coasting = true;
      return true;
    }
    if (coasting) {
      return true;
    }
    boolean stopped =
        StandstillMath.isStopped(
            vxMps, vyMps, omegaRadPerSec, kStopLinearThresholdMps, kStopOmegaThresholdRadPerSec);
    standstillSeconds =
        StandstillMath.updateStandstillSeconds(standstillSeconds, stopped, dtSeconds);
    if (standstillSeconds >= kCoastDwellSeconds) {
      coasting = true;
    }
    return coasting;
  }
}
