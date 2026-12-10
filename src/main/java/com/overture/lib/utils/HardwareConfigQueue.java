// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import java.util.Objects;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Executor;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * Single robot-wide serialized background queue for blocking vendor hardware configuration writes
 * (such as Phoenix 6 current-limit or neutral-mode {@code apply(...)} calls).
 *
 * <p>Serializing all drivetrain and mechanism configuration writes through one worker thread
 * prevents concurrent native Phoenix 6 configuration races and keeps the 20 ms Overture Loop
 * unblocked. Tests can install a synchronous {@link Executor} via {@link
 * #setExecutorForTesting(Executor)} and restore the default daemon worker with {@link
 * #resetExecutor()}.
 */
public final class HardwareConfigQueue {
  private static final Object kLock = new Object();
  private static final double kSimStartupSettleSeconds = 2.0;
  private static final long kSimStartupMaxWaitMs = 8_000L;
  private static ExecutorService defaultExecutor;
  private static volatile Executor testExecutor;
  private static volatile double simFirstEnqueueTimestampSec = Double.NaN;

  /** Utility class; not instantiable. */
  private HardwareConfigQueue() {}

  /**
   * Queues a blocking vendor configuration task on the active robot-wide serialized executor.
   * Unchecked exceptions thrown by {@code configTask} are caught and reported to the Driver Station
   * so one failing hardware write cannot terminate the shared worker thread.
   *
   * @param configTask blocking vendor configuration action to execute asynchronously
   * @throws NullPointerException if {@code configTask} is {@code null}
   */
  public static void enqueue(Runnable configTask) {
    Objects.requireNonNull(configTask, "configTask");
    Runnable safeTask = () -> runSafely(configTask);
    Executor override = testExecutor;
    if (override != null) {
      override.execute(safeTask);
      return;
    }
    synchronized (kLock) {
      ensureDefaultExecutor().execute(safeTask);
    }
  }

  /**
   * Queues a blocking neutral-mode configuration task asynchronously on real hardware. In
   * simulation, disabled Coast transitions run inline on the calling robot thread (mutually
   * exclusive with lock-step HALSim disabled config readbacks to avoid native Phoenix 6 races)
   * while enabled active-mode restoration runs asynchronously via {@link
   * #enqueueWhenSimEnabled(Runnable)}.
   *
   * @param coast {@code true} when transitioning to disabled Coast mode, {@code false} when
   *     restoring active neutral mode on enable
   * @param configTask blocking neutral-mode configuration action
   * @throws NullPointerException if {@code configTask} is {@code null}
   */
  public static void enqueueNeutralMode(boolean coast, Runnable configTask) {
    Objects.requireNonNull(configTask, "configTask");
    if (!RobotBase.isSimulation() || testExecutor != null) {
      enqueue(configTask);
      return;
    }
    if (coast) {
      runSafely(configTask);
      return;
    }
    enqueueWhenSimEnabled(configTask);
  }

  /**
   * Queues a blocking vendor configuration task asynchronously on both real hardware and
   * simulation, guarding native simulator config readbacks by waiting until startup config reads
   * settle and running only while the robot is enabled in simulation.
   *
   * @param configTask blocking vendor configuration action to execute asynchronously
   * @throws NullPointerException if {@code configTask} is {@code null}
   */
  public static void enqueueWhenSimEnabled(Runnable configTask) {
    Objects.requireNonNull(configTask, "configTask");
    if (!RobotBase.isSimulation() || testExecutor != null) {
      enqueue(configTask);
      return;
    }
    if (Double.isNaN(simFirstEnqueueTimestampSec)) {
      simFirstEnqueueTimestampSec = Timer.getTimestamp();
    }
    enqueue(
        () -> {
          awaitSimStartupSettle(true);
          if (!RobotState.isEnabled()) {
            return;
          }
          configTask.run();
        });
  }

  /**
   * Waits up to {@code timeoutMs} milliseconds for all previously enqueued background tasks on the
   * default worker to finish. Returns immediately when no background worker is running or a test
   * executor override is installed.
   *
   * @param timeoutMs maximum time to wait, in milliseconds
   * @return {@code true} if the queue drained before {@code timeoutMs} elapsed
   */
  public static boolean awaitIdle(long timeoutMs) {
    if (testExecutor != null) {
      return true;
    }
    ExecutorService exec;
    synchronized (kLock) {
      exec = defaultExecutor;
    }
    if (exec == null || exec.isShutdown()) {
      return true;
    }
    CountDownLatch barrier = new CountDownLatch(1);
    synchronized (kLock) {
      if (defaultExecutor != exec || exec.isShutdown()) {
        return true;
      }
      exec.execute(barrier::countDown);
    }
    try {
      return barrier.await(Math.max(0L, timeoutMs), TimeUnit.MILLISECONDS);
    } catch (InterruptedException ex) {
      Thread.currentThread().interrupt();
      return false;
    }
  }

  /**
   * Replaces the active executor with {@code executor} for deterministic JUnit tests (for example,
   * {@code Runnable::run} for synchronous inline execution). Pair with {@link #resetExecutor()} in
   * test teardown.
   *
   * @param executor test executor adapter
   * @throws NullPointerException if {@code executor} is {@code null}
   */
  public static void setExecutorForTesting(Executor executor) {
    testExecutor = Objects.requireNonNull(executor, "executor");
  }

  /** Restores the default single-thread daemon worker after test overrides. */
  public static void resetExecutor() {
    testExecutor = null;
    simFirstEnqueueTimestampSec = Double.NaN;
  }

  /**
   * Shuts down the default background daemon worker if it has been started. Subsequent {@link
   * #enqueue(Runnable)} calls will lazily create a fresh worker if needed.
   */
  public static void shutdown() {
    synchronized (kLock) {
      if (defaultExecutor != null) {
        defaultExecutor.shutdownNow();
        defaultExecutor = null;
      }
    }
    simFirstEnqueueTimestampSec = Double.NaN;
  }

  /**
   * Waits on the background worker until initial HALSim vendor config readbacks finish (~0.15 s of
   * sim time) so async Phoenix 6 writes never overlap startup native config reads.
   */
  private static void awaitSimStartupSettle(boolean abortWhenDisabled) {
    double startSim = simFirstEnqueueTimestampSec;
    if (Double.isNaN(startSim)) {
      return;
    }
    long deadlineNs = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(kSimStartupMaxWaitMs);
    while (Timer.getTimestamp() - startSim < kSimStartupSettleSeconds
        && System.nanoTime() < deadlineNs) {
      if (abortWhenDisabled && !RobotState.isEnabled()) {
        return;
      }
      try {
        Thread.sleep(10);
      } catch (InterruptedException ex) {
        Thread.currentThread().interrupt();
        return;
      }
    }
  }

  /** Returns the active default daemon worker, creating one if unstarted or shut down. */
  private static ExecutorService ensureDefaultExecutor() {
    if (defaultExecutor == null || defaultExecutor.isShutdown()) {
      defaultExecutor =
          Executors.newSingleThreadExecutor(
              r -> {
                Thread t = new Thread(r, "OvertureHardwareConfig");
                t.setDaemon(true);
                return t;
              });
    }
    return defaultExecutor;
  }

  /** Executes {@code configTask} and isolates unchecked exceptions from killing the worker. */
  private static void runSafely(Runnable configTask) {
    try {
      configTask.run();
    } catch (RuntimeException ex) {
      DriverStation.reportError(
          "OvertureLib HardwareConfigQueue task failed: " + ex.getMessage(), ex.getStackTrace());
    }
  }
}
