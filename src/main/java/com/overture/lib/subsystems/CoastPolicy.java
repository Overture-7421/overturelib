// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems;

import java.util.Objects;

/**
 * Shared disabled-mode neutral-mode state machine used by both the swerve chassis and default
 * mechanisms (modeled after 6328's disabled auto-coast policy).
 *
 * <p>Safety invariants:
 *
 * <ul>
 *   <li>Motors are NEVER commanded to Coast while the robot is enabled.
 *   <li>In {@link CoastRequest#AUTOMATIC} mode, motors switch to Coast only after remaining stopped
 *       continuously for {@value #kCoastDwellSeconds} seconds while disabled.
 *   <li>Once Coast latches while disabled, pushing the robot or moving a mechanism by hand in the
 *       pit will NOT re-engage Brake until the robot is enabled or {@link
 *       CoastRequest#ALWAYS_BRAKE} is requested.
 * </ul>
 */
public final class CoastPolicy {
  /** Continuous standstill dwell required before switching to Coast in AUTOMATIC mode, in s. */
  public static final double kCoastDwellSeconds = 0.50;

  /**
   * Minimum continuous disabled time after being enabled before {@link CoastRequest#ALWAYS_COAST}
   * switches to Coast, preventing rapid Brake/Coast CAN config writes during brief brownouts.
   */
  public static final double kAlwaysCoastDisableDebounceSeconds = 0.25;

  private CoastRequest request;
  private double standstillSeconds = 0.0;
  private double disabledSeconds = kAlwaysCoastDisableDebounceSeconds;
  private boolean coasting = false;

  /** Creates a coast policy defaulting to {@link CoastRequest#AUTOMATIC} in active neutral mode. */
  public CoastPolicy() {
    this(CoastRequest.AUTOMATIC);
  }

  /**
   * Creates a coast policy starting in active neutral mode with the given operator preference.
   *
   * @param initialRequest starting disabled coast preference
   */
  public CoastPolicy(CoastRequest initialRequest) {
    this.request = Objects.requireNonNull(initialRequest, "initialRequest");
  }

  /**
   * Updates the operator disabled coast preference (takes effect on the next loop tick).
   *
   * @param request non-null desired disabled neutral-mode policy
   */
  public void setRequest(CoastRequest request) {
    this.request = Objects.requireNonNull(request, "request");
  }

  /**
   * Returns the currently active operator coast preference.
   *
   * @return active {@link CoastRequest}
   */
  public CoastRequest getRequest() {
    return request;
  }

  /**
   * Returns whether the policy currently commands disabled Coast mode ({@code false} = active
   * configured neutral mode).
   *
   * @return {@code true} when currently coasting while disabled
   */
  public boolean isCoasting() {
    return coasting;
  }

  /**
   * Advances the disabled coast state machine by one loop tick and returns whether Coast mode
   * should be active.
   *
   * @param enabled {@code true} when the robot is enabled (always forces active neutral mode)
   * @param stopped {@code true} when the owning chassis or mechanism is currently at rest
   * @param dtSeconds elapsed loop period, in seconds
   * @return {@code true} for disabled Coast mode, {@code false} for active neutral mode
   */
  public boolean update(boolean enabled, boolean stopped, double dtSeconds) {
    if (enabled) {
      standstillSeconds = 0.0;
      disabledSeconds = 0.0;
      coasting = false;
      return false;
    }
    double step = Double.isFinite(dtSeconds) && dtSeconds > 0.0 ? dtSeconds : 0.0;
    disabledSeconds += step;
    if (request == CoastRequest.ALWAYS_BRAKE) {
      standstillSeconds = 0.0;
      coasting = false;
      return false;
    }
    if (request == CoastRequest.ALWAYS_COAST) {
      if (disabledSeconds >= kAlwaysCoastDisableDebounceSeconds) {
        coasting = true;
      }
      return coasting;
    }
    if (coasting) {
      return true;
    }
    if (!stopped) {
      standstillSeconds = 0.0;
      return false;
    }
    standstillSeconds += step;
    if (standstillSeconds >= kCoastDwellSeconds) {
      coasting = true;
    }
    return coasting;
  }
}
