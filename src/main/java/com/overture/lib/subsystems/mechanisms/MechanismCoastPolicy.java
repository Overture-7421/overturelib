// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.subsystems.swerve.CoastRequest;
import java.util.Objects;

/**
 * Package-private disabled auto-coast state machine for single-axis mechanisms.
 *
 * <p>Guarantees mechanisms never switch to Coast while enabled and latches Coast while disabled
 * once standstill dwell completes so moving a mechanism by hand in the pit does not re-engage
 * Brake.
 */
final class MechanismCoastPolicy {
  static final double kDefaultStopVelocityThreshold = 0.05;
  static final double kCoastDwellSeconds = 0.50;

  private CoastRequest request;
  private double standstillSeconds = 0.0;
  private boolean coasting = false;

  /**
   * Creates a mechanism coast policy initialized to {@code initialRequest}.
   *
   * @param initialRequest initial operator coast policy
   */
  MechanismCoastPolicy(CoastRequest initialRequest) {
    this.request = Objects.requireNonNull(initialRequest, "initialRequest");
  }

  /**
   * Updates the operator coast request.
   *
   * @param request non-null desired disabled neutral-mode policy
   */
  void setRequest(CoastRequest request) {
    this.request = Objects.requireNonNull(request, "request");
  }

  /**
   * Returns the active operator coast request.
   *
   * @return current {@link CoastRequest}
   */
  CoastRequest getRequest() {
    return request;
  }

  /**
   * Returns whether Coast mode is currently active.
   *
   * @return {@code true} when coasting while disabled
   */
  boolean isCoasting() {
    return coasting;
  }

  /**
   * Advances the coast state machine by one loop period.
   *
   * @param enabled {@code true} when the robot is enabled (always forces active neutral mode)
   * @param velocityUnitsPerSec current mechanism speed in mechanism units per second
   * @param dtSeconds elapsed loop period in seconds
   * @return {@code true} when Coast mode should be engaged, {@code false} for active neutral mode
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
