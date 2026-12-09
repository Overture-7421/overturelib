// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.wpilibj.Alert;
import java.util.HashMap;
import java.util.Map;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * Lightweight per-stage loop execution timer inspired by 6328's {@code LoggedTracer}.
 *
 * <p>Records the elapsed milliseconds of each named stage within a periodic cycle through {@link
 * Logging} and raises a Driver Station warning {@link Alert} whenever total cycle time exceeds a
 * configured overrun threshold (default {@code 20.0 ms}). Uses monotonic wall-clock time ({@link
 * System#nanoTime()}) by default so CPU execution cost is measured accurately both on the RoboRIO
 * and in lockstep simulation where simulated FPGA time is paused between ticks.
 */
public final class LoopTimer implements AutoCloseable {
  /** Default overrun threshold matching the standard 50 Hz WPILib robot period, in milliseconds. */
  public static final double kDefaultOverrunThresholdMs = 20.0;

  private static final double kSecondsToMillis = 1000.0;
  private static final double kNanosToSeconds = 1e-9;

  private final String logPrefix;
  private final String totalPath;
  private final double overrunThresholdMs;
  private final DoubleSupplier clockSeconds;
  private final Alert overrunAlert;
  private final Map<String, String> stagePaths = new HashMap<>();

  private double cycleStartSec = Double.NaN;
  private double lastMarkSec = Double.NaN;
  private double lastTotalMs = 0.0;
  private boolean overrun = false;

  /**
   * Creates a loop timer logging stage durations under {@code logPrefix} with the standard {@code
   * 20.0 ms} overrun threshold. Use this inside a subsystem or robot loop to pinpoint which stage
   * causes loop overruns.
   *
   * @param logPrefix telemetry path prefix (for example {@code "/Swerve/LoopTime"})
   */
  public LoopTimer(String logPrefix) {
    this(logPrefix, kDefaultOverrunThresholdMs, LoopTimer::monotonicWallSeconds);
  }

  /**
   * Creates a loop timer logging stage durations under {@code logPrefix} with a custom overrun
   * alert threshold. Use this for faster loops (such as a 100 Hz notifier) or diagnostic scopes
   * with a tighter budget than 20 ms.
   *
   * @param logPrefix telemetry path prefix
   * @param overrunThresholdMs total cycle duration above which the overrun alert activates, in ms
   */
  public LoopTimer(String logPrefix, double overrunThresholdMs) {
    this(logPrefix, overrunThresholdMs, LoopTimer::monotonicWallSeconds);
  }

  /**
   * Package-private constructor injecting a monotonic clock supplier for deterministic unit tests.
   *
   * @param logPrefix telemetry path prefix
   * @param overrunThresholdMs total cycle overrun threshold, in milliseconds
   * @param clockSeconds monotonic clock supplier, in seconds
   */
  LoopTimer(String logPrefix, double overrunThresholdMs, DoubleSupplier clockSeconds) {
    String prefix = Objects.requireNonNull(logPrefix, "logPrefix");
    if (prefix.isEmpty()) {
      throw new IllegalArgumentException("logPrefix must not be empty");
    }
    if (!Double.isFinite(overrunThresholdMs) || overrunThresholdMs <= 0.0) {
      throw new IllegalArgumentException("overrunThresholdMs must be finite and > 0");
    }
    this.logPrefix = prefix.endsWith("/") ? prefix.substring(0, prefix.length() - 1) : prefix;
    this.totalPath = this.logPrefix + "/Total";
    this.overrunThresholdMs = overrunThresholdMs;
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    this.overrunAlert =
        new Alert(
            "Timing",
            this.logPrefix
                + " overrun"
                + ": "
                + this.logPrefix
                + " exceeded "
                + overrunThresholdMs
                + " ms",
            Alert.AlertType.kWarning);
  }

  /**
   * Starts timing a new periodic cycle at the current clock timestamp. Call once at the start of
   * each loop before any {@link #mark(String)} calls.
   */
  public void begin() {
    double now = clockSeconds.getAsDouble();
    cycleStartSec = now;
    lastMarkSec = now;
  }

  /**
   * Records and logs the duration elapsed since {@link #begin()} or the previous {@code mark} call.
   * Call immediately after each logical stage (such as {@code "Sensors"}, {@code "Odometry"}, or
   * {@code "Dynamics"}).
   *
   * @param stageName short stage label appended under {@code logPrefix}
   * @return elapsed duration for this stage, in milliseconds
   */
  public double mark(String stageName) {
    Objects.requireNonNull(stageName, "stageName");
    double now = clockSeconds.getAsDouble();
    if (!Double.isFinite(lastMarkSec)) {
      cycleStartSec = now;
      lastMarkSec = now;
      return 0.0;
    }
    double elapsedMs = Math.max(0.0, (now - lastMarkSec) * kSecondsToMillis);
    lastMarkSec = now;
    Logging.logDouble(pathFor(stageName), elapsedMs, "ms", Logging.Destination.LOG_ONLY);
    return elapsedMs;
  }

  /**
   * Finishes the current cycle, logs total cycle time under {@code <logPrefix>/Total}, and updates
   * the loop-overrun alert. Call once at the end of the timed cycle.
   *
   * @return total cycle duration since {@link #begin()}, in milliseconds
   */
  public double end() {
    double now = clockSeconds.getAsDouble();
    double totalMs =
        Double.isFinite(cycleStartSec)
            ? Math.max(0.0, (now - cycleStartSec) * kSecondsToMillis)
            : 0.0;
    lastTotalMs = totalMs;
    overrun = totalMs > overrunThresholdMs;
    overrunAlert.set(overrun);
    Logging.logDouble(totalPath, totalMs, "ms", Logging.Destination.BOTH);
    cycleStartSec = Double.NaN;
    lastMarkSec = Double.NaN;
    return totalMs;
  }

  /**
   * Returns the total duration measured on the most recently completed {@link #end()} call. Use
   * this in diagnostics or telemetry summaries.
   *
   * @return last completed cycle duration, in milliseconds
   */
  public double getLastTotalMs() {
    return lastTotalMs;
  }

  /**
   * Returns whether the most recently completed cycle exceeded the configured overrun threshold.
   * Use this in tests or health monitors to check for loop overruns.
   *
   * @return {@code true} when {@link #getLastTotalMs()} exceeded the overrun threshold
   */
  public boolean isOverrun() {
    return overrun;
  }

  /**
   * Releases the underlying Driver Station overrun alert resource. Call in subsystem or test
   * teardown when disposing of a timer instance.
   */
  @Override
  public void close() {
    overrunAlert.close();
  }

  /** Looks up or caches the full telemetry path for {@code stageName}. */
  private String pathFor(String stageName) {
    return stagePaths.computeIfAbsent(stageName, name -> logPrefix + "/" + name);
  }

  /** Returns the JVM monotonic wall clock in seconds for measuring CPU execution time. */
  private static double monotonicWallSeconds() {
    return System.nanoTime() * kNanosToSeconds;
  }
}
