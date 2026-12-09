// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.SlipAwarePoseEstimator;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * Package-private chronological sample feeder bridging {@link DrivetrainIO}'s high-rate {@link
 * OdometrySample} queue and {@link SlipAwarePoseEstimator} across both 50 Hz periodic ticks and 100
 * Hz inner control mid-ticks.
 */
final class OdometrySampleFeeder {
  private final List<OdometrySample> midTickScratch = new ArrayList<>(16);
  private double lastTimestampSeconds = Double.NaN;
  private int midTickSamplesApplied = 0;

  /**
   * Feeds all queued high-rate samples and the loop-time fallback sample into {@code odometry},
   * returning total samples applied across both mid-ticks and this periodic cycle.
   *
   * @param odometry target slip-aware pose estimator
   * @param ioInputs current periodic sensor snapshot
   * @param nowSeconds current monotonic timestamp, in seconds
   * @param loopImuAccel gravity-compensated robot-frame IMU acceleration
   * @return total odometry samples integrated during the 20 ms loop window
   */
  int feedPeriodic(
      SlipAwarePoseEstimator odometry,
      DrivetrainIO.Inputs ioInputs,
      double nowSeconds,
      Translation2d loopImuAccel) {
    int applied = applyBatch(odometry, ioInputs.odometrySamples);
    if (applied == 0 || !SampleTimeMath.isDuplicateOrStale(nowSeconds, lastTimestampSeconds)) {
      odometry.updateWithTime(
          nowSeconds,
          ioInputs.yaw,
          ioInputs.modulePositions,
          loopImuAccel.getX(),
          loopImuAccel.getY(),
          ioInputs.pitchDegrees,
          ioInputs.rollDegrees);
      lastTimestampSeconds = nowSeconds;
      applied++;
    }
    int total = midTickSamplesApplied + applied;
    midTickSamplesApplied = 0;
    return total;
  }

  /**
   * Drains buffered high-rate samples from {@code io} on a 100 Hz mid-tick without performing a
   * full CAN refresh, returning the newest applied sample (or {@code null} if none were new).
   *
   * @param io hardware I/O seam
   * @param odometry target slip-aware pose estimator
   * @return newest applied {@link OdometrySample}, or {@code null}
   */
  OdometrySample drainMidTick(DrivetrainIO io, SlipAwarePoseEstimator odometry) {
    midTickScratch.clear();
    if (io.drainHighRateSamples(midTickScratch) <= 0) {
      return null;
    }
    OdometrySample newest = null;
    for (int i = 0; i < midTickScratch.size(); i++) {
      OdometrySample s = midTickScratch.get(i);
      if (SampleTimeMath.isDuplicateOrStale(s.timestampSeconds(), lastTimestampSeconds)) {
        continue;
      }
      odometry.updateWithTime(
          s.timestampSeconds(),
          s.yaw(),
          s.modulePositions(),
          s.accelXMps2(),
          s.accelYMps2(),
          s.pitchDegrees(),
          s.rollDegrees());
      lastTimestampSeconds = s.timestampSeconds();
      midTickSamplesApplied++;
      newest = s;
    }
    return newest;
  }

  /** Feeds all non-duplicate chronological samples from {@code batch} into {@code odometry}. */
  private int applyBatch(SlipAwarePoseEstimator odometry, List<OdometrySample> batch) {
    int applied = 0;
    for (int i = 0; i < batch.size(); i++) {
      OdometrySample s = batch.get(i);
      if (SampleTimeMath.isDuplicateOrStale(s.timestampSeconds(), lastTimestampSeconds)) {
        continue;
      }
      odometry.updateWithTime(
          s.timestampSeconds(),
          s.yaw(),
          s.modulePositions(),
          s.accelXMps2(),
          s.accelYMps2(),
          s.pitchDegrees(),
          s.rollDegrees());
      lastTimestampSeconds = s.timestampSeconds();
      applied++;
    }
    return applied;
  }
}
