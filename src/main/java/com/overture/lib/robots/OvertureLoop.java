// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import com.overture.lib.utils.LoopTimer;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.CopyOnWriteArrayList;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.tunable.TunableRegistry;

/**
 * Single per-period robot loop entry point that owns the ordering between tunable polling, command
 * execution, and post-scheduler hardware flushes:
 *
 * <ol>
 *   <li>{@link TunableRegistry#update()}
 *   <li>{@link CommandScheduler#run()}
 *   <li>Every registered post-scheduler flush hook (e.g. {@code SwerveChassis.flushOutputs()})
 * </ol>
 *
 * <p>Call {@link #run()} once in {@code Robot.robotPeriodic()} so subsystems achieve zero-lag
 * same-tick output flushing without callers remembering manual ordering constraints.
 */
public final class OvertureLoop {
  private static final List<Runnable> postFlushHooks = new CopyOnWriteArrayList<>();
  private static LoopTimer loopTimer;

  /** Utility class; not instantiable. */
  private OvertureLoop() {}

  /** Lazily initializes the shared loop timer so static class loading never touches HAL alerts. */
  private static LoopTimer timer() {
    if (loopTimer == null) {
      loopTimer = new LoopTimer("/OvertureLoop");
    }
    return loopTimer;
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
    Objects.requireNonNull(hook, "hook");
    postFlushHooks.add(hook);
    return () -> postFlushHooks.remove(hook);
  }

  /**
   * Unregisters a previously registered post-scheduler flush hook. Call this in a subsystem's
   * {@code close()} method during cleanup or test teardown. Safe to call with {@code null}.
   *
   * @param hook the hook runnable previously passed to {@link #registerPostFlush(Runnable)}
   */
  public static void unregisterPostFlush(Runnable hook) {
    if (hook != null) {
      postFlushHooks.remove(hook);
    }
  }

  /**
   * Clears all registered post-scheduler flush hooks. Use this in JUnit test teardown to isolate
   * tests from each other; do not call during a match.
   */
  public static void clearPostFlushes() {
    postFlushHooks.clear();
  }

  /**
   * Executes one complete Overture robot cycle in strict order: polls dashboard tunables, runs
   * {@link CommandScheduler#run()}, and flushes all registered post-scheduler hooks. Call this once
   * inside {@code Robot.robotPeriodic()} instead of calling {@code CommandScheduler.run()} directly
   * so commands take effect on the same 20 ms tick.
   */
  public static void run() {
    LoopTimer timer = timer();
    timer.begin();
    TunableRegistry.update();
    timer.mark("Tunables");
    CommandScheduler.getInstance().run();
    timer.mark("Scheduler");
    for (Runnable hook : postFlushHooks) {
      hook.run();
    }
    timer.mark("PostFlush");
    timer.end();
  }
}
