// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.util.Alert;

/**
 * Bounded retry and Driver Station alerting utilities for CTRE Phoenix 6 configuration writes and
 * bus-optimization calls.
 *
 * <p>A transient CAN frame drop during robot startup can otherwise silently leave a motor or
 * encoder with factory defaults (wrong inversion, missing current limits, or zero magnet offset).
 * Use {@link #tryUntilOK(int, Supplier)} and {@link #applyWithAlert(int, Supplier, Alert, String)}
 * so boot configuration retries automatically and latches a high-priority Driver Station alert if a
 * device remains unreachable.
 */
public final class PhoenixUtil {
  /** Default number of configuration attempts during device construction and boot. */
  public static final int kDefaultBootAttempts = 5;

  /** Default number of configuration attempts for asynchronous runtime updates. */
  public static final int kDefaultRuntimeAttempts = 3;

  /** Utility class; not instantiable. */
  private PhoenixUtil() {}

  /**
   * Executes {@code action} up to {@code maxAttempts} times until Phoenix returns an OK {@link
   * StatusCode}. Use this for any idempotent Phoenix 6 configurator or bus-optimization call.
   *
   * @param maxAttempts maximum number of attempts (must be at least {@code 1})
   * @param action Phoenix 6 operation returning a {@link StatusCode}
   * @return {@link StatusCode#OK} (or another OK status) on success, or the final failing {@link
   *     StatusCode}
   * @throws IllegalArgumentException if {@code maxAttempts < 1}
   * @throws NullPointerException if {@code action} is {@code null}
   */
  public static StatusCode tryUntilOK(int maxAttempts, Supplier<StatusCode> action) {
    if (maxAttempts < 1) {
      throw new IllegalArgumentException("maxAttempts must be >= 1");
    }
    Objects.requireNonNull(action, "action");
    StatusCode lastStatus = StatusCode.GeneralError;
    for (int attempt = 0; attempt < maxAttempts; attempt++) {
      StatusCode status = action.get();
      if (status != null && status.isOK()) {
        return status;
      }
      lastStatus = status != null ? status : StatusCode.GeneralError;
    }
    return lastStatus;
  }

  /**
   * Retries a Phoenix 6 configuration operation up to {@code maxAttempts} times, clearing {@code
   * failureAlert} on success or latching {@code failureAlert} and reporting a Driver Station error
   * if all attempts fail.
   *
   * @param maxAttempts maximum number of attempts (must be at least {@code 1})
   * @param action Phoenix 6 configurator action returning a {@link StatusCode}
   * @param failureAlert optional Driver Station alert to latch on persistent failure (nullable)
   * @param deviceLabel human-readable device label used in alert and error messages
   * @return {@code true} if the configuration succeeded within {@code maxAttempts}; {@code false}
   *     otherwise
   * @throws IllegalArgumentException if {@code maxAttempts < 1}
   * @throws NullPointerException if {@code action} or {@code deviceLabel} is {@code null}
   */
  public static boolean applyWithAlert(
      int maxAttempts, Supplier<StatusCode> action, Alert failureAlert, String deviceLabel) {
    Objects.requireNonNull(deviceLabel, "deviceLabel");
    StatusCode status = tryUntilOK(maxAttempts, action);
    if (status.isOK()) {
      if (failureAlert != null) {
        failureAlert.set(false);
      }
      return true;
    }
    String message =
        deviceLabel
            + " configuration failed after "
            + maxAttempts
            + " attempt(s): "
            + status.getName()
            + " ("
            + status.getDescription()
            + ")";
    if (failureAlert != null) {
      failureAlert.setText(message);
      failureAlert.set(true);
    }
    DriverStationErrors.reportError(message, false);
    return false;
  }

  /**
   * Retries a runtime asynchronous Phoenix 6 configuration write (such as neutral-mode or dynamic
   * supply-current-limit updates) up to {@value #kDefaultRuntimeAttempts} times, reporting a Driver
   * Station warning without throwing if every attempt fails.
   *
   * @param action Phoenix 6 configurator action returning a {@link StatusCode}
   * @param deviceLabel human-readable device label used in warning messages
   * @return {@code true} if the runtime configuration succeeded; {@code false} otherwise
   * @throws NullPointerException if {@code action} or {@code deviceLabel} is {@code null}
   */
  public static boolean applyRuntimeConfig(Supplier<StatusCode> action, String deviceLabel) {
    Objects.requireNonNull(deviceLabel, "deviceLabel");
    StatusCode status = tryUntilOK(kDefaultRuntimeAttempts, action);
    if (status.isOK()) {
      return true;
    }
    DriverStationErrors.reportWarning(
        deviceLabel
            + " runtime configuration failed after "
            + kDefaultRuntimeAttempts
            + " attempt(s): "
            + status.getName()
            + " ("
            + status.getDescription()
            + ")",
        false);
    return false;
  }

  /**
   * Formats a compact CAN bus suffix for Driver Station alerts and log messages (for example {@code
   * "@OverCANivore"} for a named bus or {@code ""} for the default RIO bus).
   *
   * @param bus CAN bus handle (nullable)
   * @return formatted bus suffix, or empty string for the default bus
   */
  public static String formatBusLabel(CANBus bus) {
    return (bus != null && !bus.getName().isEmpty()) ? ("@" + bus.getName()) : "";
  }
}
