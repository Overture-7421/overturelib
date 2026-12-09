// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import edu.wpi.first.wpilibj.DriverStation;
import java.util.Objects;
import java.util.concurrent.Executor;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Single robot-wide serialized background queue for blocking vendor hardware configuration writes
 * (such as Phoenix 6 current-limit or neutral-mode {@code apply(...)} calls).
 *
 * <p>Serializing all drivetrain and mechanism configuration writes through one worker thread
 * prevents concurrent native Phoenix 6 configuration races and keeps the 20 ms main robot loop
 * unblocked. Tests can install a synchronous {@link Executor} via {@link
 * #setExecutorForTesting(Executor)} and restore the default daemon worker with {@link
 * #resetExecutor()}.
 */
public final class HardwareConfigQueue {
  private static final Object kLock = new Object();
  private static ExecutorService defaultExecutor;
  private static volatile Executor testExecutor;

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
    Executor exec = resolveExecutor();
    if (exec == null) {
      return;
    }
    exec.execute(() -> runSafely(configTask));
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
  }

  /** Returns the injected test executor when present, or the lazy shared daemon worker. */
  private static Executor resolveExecutor() {
    Executor override = testExecutor;
    if (override != null) {
      return override;
    }
    synchronized (kLock) {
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
