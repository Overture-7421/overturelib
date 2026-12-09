// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;

/**
 * Pure timestamp compensation and ordering math for high-rate odometry sampling.
 *
 * <p>Converts vendor signal latencies (durations) onto the chassis FPGA/monotonic clock so samples
 * align cleanly with {@code SlipAwarePoseEstimator} and {@code OverVision} timestamps in both real
 * matches and lockstep simulation.
 */
final class SampleTimeMath {
  /** Upper bound on plausible CAN signal latency, in seconds. */
  static final double kMaxPlausibleLatencySeconds = 0.1;

  /** Minimum timestamp advance required to treat a sample as distinct, in seconds. */
  static final double kDuplicateEpsilonSeconds = 1e-4;

  /** Utility class; not instantiable. */
  private SampleTimeMath() {}

  /**
   * Computes a chassis-clock sample timestamp from the current clock reading and a signal latency.
   *
   * @param nowSeconds current chassis monotonic/FPGA clock reading, in seconds
   * @param signalLatencySeconds age of the sensor signal, in seconds (non-finite treated as 0)
   * @return latency-compensated sample timestamp on the chassis clock, in seconds
   */
  static double latencyCompensatedTimestamp(double nowSeconds, double signalLatencySeconds) {
    double clampedLatency = clampLatencySeconds(signalLatencySeconds);
    return nowSeconds - clampedLatency;
  }

  /**
   * Averages finite latencies clamped to {@code [0, 0.1] s}, returning {@code 0.0} when none are
   * finite.
   *
   * @param latenciesSeconds array of individual signal latencies, in seconds
   * @return mean clamped latency, in seconds
   */
  static double averageLatencySeconds(double... latenciesSeconds) {
    if (latenciesSeconds == null || latenciesSeconds.length == 0) {
      return 0.0;
    }
    double sum = 0.0;
    int count = 0;
    for (double latency : latenciesSeconds) {
      if (Double.isFinite(latency)) {
        sum += clampLatencySeconds(latency);
        count++;
      }
    }
    return count > 0 ? sum / count : 0.0;
  }

  /**
   * Returns {@code true} when {@code candidateSeconds} does not strictly advance past {@code
   * lastAcceptedSeconds} by more than {@link #kDuplicateEpsilonSeconds}.
   *
   * @param candidateSeconds timestamp of the incoming sample, in seconds
   * @param lastAcceptedSeconds timestamp of the last sample fed to odometry, in seconds ({@code
   *     NaN} if none)
   * @return {@code true} if the candidate should be skipped as a duplicate or out-of-order
   *     timestamp
   */
  static boolean isDuplicateOrStale(double candidateSeconds, double lastAcceptedSeconds) {
    if (!Double.isFinite(candidateSeconds)) {
      return true;
    }
    if (!Double.isFinite(lastAcceptedSeconds)) {
      return false;
    }
    return candidateSeconds <= lastAcceptedSeconds + kDuplicateEpsilonSeconds;
  }

  /** Clamps a single latency value into {@code [0, kMaxPlausibleLatencySeconds]}. */
  private static double clampLatencySeconds(double latencySeconds) {
    if (!Double.isFinite(latencySeconds)) {
      return 0.0;
    }
    return MathUtil.clamp(latencySeconds, 0.0, kMaxPlausibleLatencySeconds);
  }
}
