// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.subsystems.swerve.CoastRequest;
import java.util.Objects;

/**
 * Internal state machine that decides when a disabled mechanism should switch between Brake mode
 * (resists movement) and Coast mode (spins freely by hand in the pit).
 *
 * <p>Safety rules: while the robot is enabled, Coast mode is NEVER allowed so mechanisms keep full
 * holding strength during a match. In {@link CoastRequest#AUTOMATIC} mode, once the robot is
 * disabled and the mechanism stays stopped for 0.5 seconds (standstill <em>dwell</em>), Coast mode
 * latches on so moving it by hand in the pit does not fight you by turning Brake back on.
 */
final class MechanismCoastPolicy {
  static final double kDefaultStopVelocityThreshold = 0.05;
  static final double kCoastDwellSeconds = 0.50;

  private CoastRequest request;
  private double standstillSeconds = 0.0;
  private boolean coasting = false;

  /**
   * Creates a coast policy starting in Brake mode with the given operator preference.
   *
   * @param initialRequest starting disabled coast mode preference
   */
  MechanismCoastPolicy(CoastRequest initialRequest) {
    this.request = Objects.requireNonNull(initialRequest, "initialRequest");
  }

  /**
   * Changes the operator's disabled coast preference (takes effect on the next loop tick).
   *
   * @param request non-null disabled coast mode preference
   */
  void setRequest(CoastRequest request) {
    this.request = Objects.requireNonNull(request, "request");
  }

  /**
   * Returns the currently selected disabled coast preference.
   *
   * @return active {@link CoastRequest}
   */
  CoastRequest getRequest() {
    return request;
  }

  /**
   * Returns {@code true} if Coast mode is currently active.
   *
   * @return {@code true} when coasting while disabled
   */
  boolean isCoasting() {
    return coasting;
  }

  /**
   * Steps the disabled coast state machine forward by one robot loop tick.
   *
   * @param enabled {@code true} when the robot is enabled (always forces active neutral mode)
   * @param velocityUnitsPerSec current mechanism speed in mechanism units per second
   * @param dtSeconds time elapsed since the last loop tick, in seconds
   * @return {@code true} to put motors in Coast mode, {@code false} to keep normal neutral mode
   */
  boolean update(boolean enabled, double velocityUnitsPerSec, double dtSeconds) {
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
        MechanismMath.isMechanismStopped(velocityUnitsPerSec, kDefaultStopVelocityThreshold);
    standstillSeconds = MechanismMath.updateDwellSeconds(standstillSeconds, stopped, dtSeconds);
    if (standstillSeconds >= kCoastDwellSeconds) {
      coasting = true;
    }
    return coasting;
  }
}
