// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import com.overture.lib.utils.LoopTimer;
import com.overture.lib.utils.OvertureLibVersion;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.CopyOnWriteArrayList;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.tunable.TunableRegistry;

/**
 * Per-period robot loop coordinator that owns the ordering between tunable polling, command
 * execution, and post-scheduler hardware flushes:
 *
 * <ol>
 *   <li>{@link TunableRegistry#update()}
 *   <li>{@link CommandScheduler#run()}
 *   <li>Every registered post-scheduler flush hook (e.g. {@code SwerveChassis.flushOutputs()})
 * </ol>
 *
 * <p>Call {@link #run()} once in {@code Robot.robotPeriodic()} so subsystems achieve zero-lag
 * same-tick output flushing without callers remembering manual ordering constraints. Tests can
 * instantiate isolated {@code OvertureLoop} instances instead of mutating process-wide static
 * hooks.
 */
public final class OvertureLoop implements AutoCloseable {
  private static final OvertureLoop kDefault = new OvertureLoop("/OvertureLoop");
  private static final int kTunableUpdateIntervalTicks = 5;

  private final List<Runnable> postFlushHooks = new CopyOnWriteArrayList<>();
  private final String lazyTimerPrefix;
  private LoopTimer loopTimer;
  private int tunableTickCounter = 0;

  /**
   * Constructs an isolated {@code OvertureLoop} with its own post-flush hook registry and no global
   * HAL alert allocation. Use this in JUnit tests to avoid sharing static hooks or colliding on the
   * default {@code "/OvertureLoop"} timer alert.
   */
  public OvertureLoop() {
    this.lazyTimerPrefix = null;
    this.loopTimer = null;
  }

  /**
   * Constructs an isolated {@code OvertureLoop} backed by an injected {@link LoopTimer} (for
   * example, using a custom prefix or deterministic clock in tests).
   *
   * @param loopTimer custom loop timer, or {@code null} to run without stage timing
   */
  public OvertureLoop(LoopTimer loopTimer) {
    this.lazyTimerPrefix = null;
    this.loopTimer = loopTimer;
  }

  /** Private constructor for the default loop whose {@link LoopTimer} is initialized lazily. */
  private OvertureLoop(String lazyTimerPrefix) {
    this.lazyTimerPrefix = lazyTimerPrefix;
    this.loopTimer = null;
  }

  /**
   * Returns the default process-wide {@code OvertureLoop} instance used by {@link #run()} and
   * {@link #registerPostFlush(Runnable)}.
   *
   * @return default robot loop instance
   */
  public static OvertureLoop defaultLoop() {
    return kDefault;
  }

  /** Lazily initializes this loop's timer and publishes library build metadata once on startup. */
  private LoopTimer timer() {
    if (loopTimer == null && lazyTimerPrefix != null) {
      loopTimer = new LoopTimer(lazyTimerPrefix);
      OvertureLibVersion.logTelemetry();
    }
    return loopTimer;
  }

  /**
   * Registers a post-scheduler flush hook on this loop instance.
   *
   * @param hook runnable invoked after {@link CommandScheduler#run()} on every cycle
   * @return handle whose {@link AutoCloseable#close()} unregisters the hook
   * @throws NullPointerException if {@code hook} is {@code null}
   */
  public AutoCloseable registerHook(Runnable hook) {
    Objects.requireNonNull(hook, "hook");
    postFlushHooks.add(hook);
    return () -> postFlushHooks.remove(hook);
  }

  /**
   * Unregisters a previously registered post-scheduler flush hook from this loop instance. Safe to
   * call with {@code null}.
   *
   * @param hook hook previously passed to {@link #registerHook(Runnable)}
   */
  public void unregisterHook(Runnable hook) {
    if (hook != null) {
      postFlushHooks.remove(hook);
    }
  }

  /** Clears all post-scheduler flush hooks registered on this loop instance. */
  public void clearHooks() {
    postFlushHooks.clear();
  }

  /**
   * Executes one complete Overture robot cycle on this loop instance: polls dashboard tunables,
   * runs {@link CommandScheduler#run()}, and invokes every hook registered on this instance.
   */
  public void executeCycle() {
    LoopTimer timer = timer();
    if (timer != null) {
      timer.begin();
    }
    if ((tunableTickCounter++ % kTunableUpdateIntervalTicks) == 0) {
      TunableRegistry.update();
    }
    if (timer != null) {
      timer.mark("Tunables");
    }
    CommandScheduler.getInstance().run();
    if (timer != null) {
      timer.mark("Scheduler");
    }
    for (Runnable hook : postFlushHooks) {
      hook.run();
    }
    if (timer != null) {
      timer.mark("PostFlush");
      timer.end();
    }
  }

  /** Clears this loop's hooks and closes its {@link LoopTimer} alert if initialized. */
  @Override
  public void close() {
    postFlushHooks.clear();
    if (loopTimer != null) {
      loopTimer.close();
      loopTimer = null;
    }
  }

  /**
   * Registers a post-scheduler flush hook executed at the end of every {@link #run()} call,
   * immediately after {@link CommandScheduler#run()}. Use this when writing a custom subsystem that
   * collects command intents during the tick and pushes hardware outputs once at the end with zero
   * one-tick lag (as {@code SwerveChassis} does automatically).
   *
   * @param hook runnable invoked after {@link CommandScheduler#run()} on every loop
   * @return handle whose {@link AutoCloseable#close()} unregisters the hook
   * @throws NullPointerException if {@code hook} is {@code null}
   */
  public static AutoCloseable registerPostFlush(Runnable hook) {
    return kDefault.registerHook(hook);
  }

  /**
   * Unregisters a previously registered post-scheduler flush hook from the default loop. Call this
   * in a subsystem's {@code close()} method during cleanup or test teardown. Safe to call with
   * {@code null}.
   *
   * @param hook the hook runnable previously passed to {@link #registerPostFlush(Runnable)}
   */
  public static void unregisterPostFlush(Runnable hook) {
    kDefault.unregisterHook(hook);
  }

  /**
   * Clears all registered post-scheduler flush hooks on the default loop. Prefer isolated {@code
   * new OvertureLoop()} instances in new unit tests.
   */
  public static void clearPostFlushes() {
    kDefault.clearHooks();
  }

  /**
   * Executes one complete Overture robot cycle on the default loop in strict order: polls dashboard
   * tunables, runs {@link CommandScheduler#run()}, and flushes all registered post-scheduler hooks.
   * Call this once inside {@code Robot.robotPeriodic()} instead of calling {@code
   * CommandScheduler.run()} directly so commands take effect on the same 20 ms tick.
   */
  public static void run() {
    kDefault.executeCycle();
  }
}
