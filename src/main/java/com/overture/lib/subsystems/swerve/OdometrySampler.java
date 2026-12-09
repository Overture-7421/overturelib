// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Threads;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Supplier;

/**
 * High-rate (250 Hz) odometry sampler pushing timestamped {@link OdometrySample} snapshots into an
 * {@link OdometryQueue}.
 *
 * <p>Uses a dedicated real-time daemon thread (driven by blocking CANivore {@code waitForAll}) on
 * real CAN-FD hardware, and a sim-time-aware WPILib {@link Notifier} (calling non-blocking {@code
 * refreshAll}) in simulation and on non-FD CAN buses so lockstep simulation runs deterministically.
 */
final class OdometrySampler implements AutoCloseable {
  /** Default high-rate odometry sampling frequency, in Hz. */
  static final double kDefaultRateHz = 250.0;

  private final Runnable blockingWaitStep;
  private final Runnable nonBlockingRefreshStep;
  private final Supplier<OdometrySample> sampleCapture;
  private final OdometryQueue queue;
  private final double rateHz;
  private final AtomicBoolean running = new AtomicBoolean(false);

  private Thread rtThread;
  private Notifier notifier;

  /**
   * Creates an unstarted sampler with injected refresh and capture callbacks (for unit tests and
   * production {@link PhoenixDrivetrainIO}).
   *
   * @param blockingWaitStep blocking wait step used on real CAN-FD buses (e.g. {@code waitForAll})
   * @param nonBlockingRefreshStep non-blocking refresh step used by HAL {@link Notifier}
   * @param sampleCapture supplier reading and building an immutable {@link OdometrySample}
   * @param queue destination bounded ring buffer
   * @param rateHz target sampling frequency, in Hz (must be positive and finite)
   */
  OdometrySampler(
      Runnable blockingWaitStep,
      Runnable nonBlockingRefreshStep,
      Supplier<OdometrySample> sampleCapture,
      OdometryQueue queue,
      double rateHz) {
    if (!Double.isFinite(rateHz) || rateHz <= 0.0) {
      throw new IllegalArgumentException("rateHz must be finite and > 0");
    }
    this.blockingWaitStep = Objects.requireNonNull(blockingWaitStep, "blockingWaitStep");
    this.nonBlockingRefreshStep =
        Objects.requireNonNull(nonBlockingRefreshStep, "nonBlockingRefreshStep");
    this.sampleCapture = Objects.requireNonNull(sampleCapture, "sampleCapture");
    this.queue = Objects.requireNonNull(queue, "queue");
    this.rateHz = rateHz;
  }

  /**
   * Starts high-rate background sampling. Uses a real-time daemon thread when {@code
   * useBlockingThread} is {@code true} (real robot on CAN-FD), or a HAL {@link Notifier} otherwise.
   *
   * @param useBlockingThread {@code true} on real CAN-FD hardware; {@code false} for HAL Notifier
   */
  void start(boolean useBlockingThread) {
    if (!running.compareAndSet(false, true)) {
      return;
    }
    if (useBlockingThread && RobotBase.isReal()) {
      startRealtimeThread();
    } else {
      startNotifier();
    }
  }

  /** Executes one non-blocking refresh-and-capture cycle and enqueues the sample if non-null. */
  void pollOnce() {
    nonBlockingRefreshStep.run();
    captureAndEnqueue();
  }

  /** Stops the background sampling thread or HAL Notifier and releases resources. */
  @Override
  public void close() {
    running.set(false);
    if (notifier != null) {
      notifier.stop();
      notifier.close();
      notifier = null;
    }
    if (rtThread != null) {
      rtThread.interrupt();
      try {
        rtThread.join(100);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
      }
      rtThread = null;
    }
  }

  /** Starts the HAL {@link Notifier} invoking {@link #pollOnce()} at {@link #rateHz}. */
  private void startNotifier() {
    notifier = new Notifier(this::pollOnce);
    notifier.setName("OvertureOdometryNotifier");
    notifier.startPeriodic(1.0 / rateHz);
  }

  /** Starts a real-time priority daemon thread driven by {@link #blockingWaitStep}. */
  private void startRealtimeThread() {
    rtThread = new Thread(this::runThreadLoop, "OvertureOdometryRT");
    rtThread.setDaemon(true);
    rtThread.start();
  }

  /** Main loop of the real-time CAN-FD sampler thread. */
  private void runThreadLoop() {
    Threads.setCurrentThreadPriority(true, 1);
    while (running.get() && !Thread.currentThread().isInterrupted()) {
      blockingWaitStep.run();
      if (running.get()) {
        captureAndEnqueue();
      }
    }
  }

  /** Captures one immutable sample and pushes it into {@link #queue} if non-null. */
  private void captureAndEnqueue() {
    OdometrySample sample = sampleCapture.get();
    if (sample != null) {
      queue.offer(sample);
    }
  }
}
