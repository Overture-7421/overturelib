// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.SlipAwarePoseEstimator;
import edu.wpi.first.math.MathUtil;
import java.util.List;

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

  /** Result of feeding pending high-rate odometry samples into {@link SlipAwarePoseEstimator}. */
  record FeedResult(double lastTimestampSeconds, int appliedCount, OdometrySample newestSample) {}

  /**
   * Returns the index of the last sample in {@code samples} that strictly advances past {@code
   * lastAcceptedSeconds}, or {@code -1} if none do.
   */
  static int lastNewSampleIndex(List<OdometrySample> samples, double lastAcceptedSeconds) {
    int lastNewIdx = -1;
    double projectedLastTs = lastAcceptedSeconds;
    for (int i = 0; i < samples.size(); i++) {
      double ts = samples.get(i).timestampSeconds();
      if (!isDuplicateOrStale(ts, projectedLastTs)) {
        projectedLastTs = ts;
        lastNewIdx = i;
      }
    }
    return lastNewIdx;
  }

  /**
   * Feeds strictly-newer {@code samples} into {@code odometry} chronologically, attaching {@code
   * loopAccelX/Y} to the newest drained sample if finite and the sample's own accel is non-finite.
   */
  static FeedResult feedHighRateSamples(
      SlipAwarePoseEstimator odometry,
      List<OdometrySample> samples,
      double lastAcceptedSeconds,
      double loopAccelX,
      double loopAccelY) {
    boolean hasLoopImu = Double.isFinite(loopAccelX) && Double.isFinite(loopAccelY);
    int lastNewIdx = hasLoopImu ? lastNewSampleIndex(samples, lastAcceptedSeconds) : -1;
    double lastTs = lastAcceptedSeconds;
    int applied = 0;
    OdometrySample newest = null;
    for (int i = 0; i < samples.size(); i++) {
      OdometrySample s = samples.get(i);
      if (isDuplicateOrStale(s.timestampSeconds(), lastTs)) {
        continue;
      }
      boolean useLoopImu =
          i == lastNewIdx && (!Double.isFinite(s.accelXMps2()) || !Double.isFinite(s.accelYMps2()));
      odometry.updateWithTime(
          s.timestampSeconds(),
          s.yaw(),
          s.modulePositions(),
          useLoopImu ? loopAccelX : s.accelXMps2(),
          useLoopImu ? loopAccelY : s.accelYMps2(),
          s.pitchDegrees(),
          s.rollDegrees());
      lastTs = s.timestampSeconds();
      newest = s;
      applied++;
    }
    return new FeedResult(lastTs, applied, newest);
  }

  /** Clamps a single latency value into {@code [0, kMaxPlausibleLatencySeconds]}. */
  private static double clampLatencySeconds(double latencySeconds) {
    if (!Double.isFinite(latencySeconds)) {
      return 0.0;
    }
    return MathUtil.clamp(latencySeconds, 0.0, kMaxPlausibleLatencySeconds);
  }
}
