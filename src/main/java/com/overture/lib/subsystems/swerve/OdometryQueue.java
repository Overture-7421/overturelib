// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import java.util.List;
import java.util.Objects;

/**
 * Thread-safe bounded ring buffer transferring high-rate {@link OdometrySample} snapshots from
 * {@link OdometrySampler} to the main chassis loop without blocking the producer.
 *
 * <p>When full, the oldest sample is overwritten so the main loop always receives the freshest
 * consecutive window.
 */
final class OdometryQueue {
  /** Default capacity (~128 ms of 250 Hz samples). */
  static final int kDefaultCapacity = 32;

  private final OdometrySample[] buffer;
  private int head = 0;
  private int count = 0;
  private long droppedCount = 0;

  /** Creates a bounded odometry queue with the default capacity ({@value #kDefaultCapacity}). */
  OdometryQueue() {
    this(kDefaultCapacity);
  }

  /**
   * Creates a bounded odometry queue with a fixed {@code capacity}.
   *
   * @param capacity maximum number of samples retained before dropping oldest (must be {@code >=
   *     1})
   */
  OdometryQueue(int capacity) {
    if (capacity < 1) {
      throw new IllegalArgumentException("capacity must be >= 1");
    }
    this.buffer = new OdometrySample[capacity];
  }

  /**
   * Appends a sample to the queue, dropping the oldest entry if the ring buffer is full.
   *
   * @param sample immutable odometry sample to enqueue
   */
  synchronized void offer(OdometrySample sample) {
    Objects.requireNonNull(sample, "sample");
    int tail = (head + count) % buffer.length;
    buffer[tail] = sample;
    if (count == buffer.length) {
      head = (head + 1) % buffer.length;
      droppedCount++;
    } else {
      count++;
    }
  }

  /**
   * Drains all queued samples in oldest-to-newest FIFO order into {@code dest} and empties the
   * queue.
   *
   * @param dest destination list receiving drained samples (not cleared by this method)
   * @return number of samples drained
   */
  synchronized int drainInto(List<OdometrySample> dest) {
    Objects.requireNonNull(dest, "dest");
    int drained = count;
    for (int i = 0; i < drained; i++) {
      int idx = (head + i) % buffer.length;
      dest.add(buffer[idx]);
      buffer[idx] = null;
    }
    head = 0;
    count = 0;
    return drained;
  }

  /** Removes all queued samples without resetting {@link #droppedCount()}. */
  synchronized void clear() {
    for (int i = 0; i < count; i++) {
      buffer[(head + i) % buffer.length] = null;
    }
    head = 0;
    count = 0;
  }

  /** Returns the current number of buffered samples waiting to be drained. */
  synchronized int size() {
    return count;
  }

  /** Returns the total number of oldest samples dropped due to ring overflow since creation. */
  synchronized long droppedCount() {
    return droppedCount;
  }
}
