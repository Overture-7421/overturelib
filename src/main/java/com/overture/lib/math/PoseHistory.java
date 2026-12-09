// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.Arrays;
import java.util.Optional;

/**
 * Package-private power-of-two ring buffer of preallocated EKF pose snapshots for {@link
 * SlipAwarePoseEstimator}, supporting latency-compensated interpolation and out-of-order vision
 * replay without steady-state heap allocations.
 */
final class PoseHistory {
  /** Reusable per-step EKF state snapshot stored inside {@link PoseHistory}. */
  static final class Snapshot {
    double timestampSec;
    double x;
    double y;
    double thetaRad;
    final double[] P = new double[9];
    double twistDx;
    double twistDy;
    double twistDtheta;
    double omegaRadPerSec;
    final double[] QBody = new double[9];
    VisionMeasurement[] appliedVision = new VisionMeasurement[4];
    int appliedVisionCount;

    /** Constructs an empty preallocated snapshot slot. */
    Snapshot() {}

    /** Releases stored vision references so expired slots do not retain old measurements. */
    void clearVision() {
      Arrays.fill(appliedVision, 0, appliedVisionCount, null);
      appliedVisionCount = 0;
    }

    /**
     * Records a vision measurement fused at this snapshot so later out-of-order replays preserve
     * it.
     *
     * @param meas accepted vision measurement
     */
    void addVision(VisionMeasurement meas) {
      if (appliedVisionCount == appliedVision.length) {
        appliedVision = Arrays.copyOf(appliedVision, appliedVision.length * 2);
      }
      appliedVision[appliedVisionCount++] = meas;
    }

    /**
     * Converts this snapshot's scalar pose fields into a WPILib {@link Pose2d}.
     *
     * @return field pose in meters and radians
     */
    Pose2d toPose2d() {
      return new Pose2d(x, y, new Rotation2d(thetaRad));
    }
  }

  private Snapshot[] ring;
  private int head;
  private int size;

  /**
   * Constructs a ring buffer preallocated to {@code initialPowerOfTwoCapacity} snapshot slots.
   *
   * @param initialPowerOfTwoCapacity initial ring capacity (must be a positive power of two)
   */
  PoseHistory(int initialPowerOfTwoCapacity) {
    this.ring = new Snapshot[initialPowerOfTwoCapacity];
    for (int i = 0; i < initialPowerOfTwoCapacity; i++) {
      this.ring[i] = new Snapshot();
    }
  }

  /**
   * Returns the number of buffered snapshots currently retained.
   *
   * @return buffered snapshot count
   */
  int size() {
    return size;
  }

  /**
   * Returns whether no snapshots are buffered.
   *
   * @return {@code true} when empty
   */
  boolean isEmpty() {
    return size == 0;
  }

  /**
   * Returns the snapshot at logical index {@code index} ({@code 0} = oldest, {@code size - 1} =
   * newest).
   *
   * @param index logical index in {@code [0, size - 1]}
   * @return snapshot reference
   */
  Snapshot at(int index) {
    return ring[(head + index) & (ring.length - 1)];
  }

  /**
   * Returns the oldest buffered snapshot.
   *
   * @return oldest snapshot
   */
  Snapshot oldest() {
    return at(0);
  }

  /**
   * Returns the newest buffered snapshot.
   *
   * @return newest snapshot
   */
  Snapshot latest() {
    return at(size - 1);
  }

  /** Clears all buffered snapshots and drops retained vision measurement references. */
  void clear() {
    int mask = ring.length - 1;
    for (int i = 0; i < size; i++) {
      ring[(head + i) & mask].clearVision();
    }
    head = 0;
    size = 0;
  }

  /**
   * Appends and returns a cleared snapshot slot, doubling capacity if the ring is full.
   *
   * @return newly appended snapshot slot ready to populate
   */
  Snapshot push() {
    if (size == ring.length) {
      expand();
    }
    int slotIndex = (head + size) & (ring.length - 1);
    size++;
    Snapshot snap = ring[slotIndex];
    snap.clearVision();
    return snap;
  }

  /** Doubles the ring buffer while preserving chronological ordering of existing snapshots. */
  private void expand() {
    int oldCap = ring.length;
    int newCap = oldCap * 2;
    Snapshot[] expanded = new Snapshot[newCap];
    int mask = oldCap - 1;
    for (int i = 0; i < size; i++) {
      expanded[i] = ring[(head + i) & mask];
    }
    for (int i = size; i < newCap; i++) {
      expanded[i] = new Snapshot();
    }
    ring = expanded;
    head = 0;
  }

  /**
   * Drops snapshots older than {@code newestTimestampSec - historyWindowSeconds}, keeping at least
   * one entry.
   *
   * @param newestTimestampSec timestamp of the latest snapshot, in seconds
   * @param historyWindowSeconds duration of history to retain, in seconds
   */
  void trimExpired(double newestTimestampSec, double historyWindowSeconds) {
    int mask = ring.length - 1;
    double minTimestamp = newestTimestampSec - historyWindowSeconds;
    while (size > 1 && ring[head].timestampSec < minTimestamp) {
      ring[head].clearVision();
      head = (head + 1) & mask;
      size--;
    }
  }

  /**
   * Binary-searches for the first logical index whose {@code timestampSec >= timestampSeconds}, or
   * the newest index if all snapshots are earlier.
   *
   * @param timestampSeconds target query timestamp, in seconds
   * @return logical index in {@code [0, size - 1]}
   */
  int findFirstAtOrAfter(double timestampSeconds) {
    int lo = 0;
    int hi = size - 1;
    int idx = hi;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (at(mid).timestampSec >= timestampSeconds) {
        idx = mid;
        hi = mid - 1;
      } else {
        lo = mid + 1;
      }
    }
    return idx;
  }

  /**
   * Samples the buffered pose history at {@code timestampSeconds} via linear SE(2) interpolation,
   * clamping to the buffer endpoints.
   *
   * @param timestampSeconds query timestamp, in seconds
   * @return interpolated pose, or empty when no snapshots exist or {@code timestampSeconds} is
   *     non-finite
   */
  Optional<Pose2d> sampleAt(double timestampSeconds) {
    if (size == 0 || !Double.isFinite(timestampSeconds)) {
      return Optional.empty();
    }
    Snapshot first = oldest();
    if (timestampSeconds <= first.timestampSec || size == 1) {
      return Optional.of(first.toPose2d());
    }
    Snapshot last = latest();
    if (timestampSeconds >= last.timestampSec) {
      return Optional.of(last.toPose2d());
    }
    int upperIdx = findFirstAtOrAfter(timestampSeconds);
    if (upperIdx == 0) {
      return Optional.of(first.toPose2d());
    }
    Snapshot before = at(upperIdx - 1);
    Snapshot after = at(upperIdx);
    double span = after.timestampSec - before.timestampSec;
    if (span <= 1e-9) {
      return Optional.of(after.toPose2d());
    }
    double t = (timestampSeconds - before.timestampSec) / span;
    return Optional.of(before.toPose2d().interpolate(after.toPose2d(), t));
  }
}
