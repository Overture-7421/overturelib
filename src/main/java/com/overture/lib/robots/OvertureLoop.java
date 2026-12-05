// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import com.overture.lib.tunables.TunableRegistry;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.CopyOnWriteArrayList;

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

  private OvertureLoop() {}

  /**
   * Registers a post-scheduler flush hook executed at the end of every {@link #run()} call.
   *
   * @param hook runnable invoked after {@link CommandScheduler#run()}
   * @return handle whose {@link AutoCloseable#close()} unregisters the hook
   */
  public static AutoCloseable registerPostFlush(Runnable hook) {
    Objects.requireNonNull(hook, "hook");
    postFlushHooks.add(hook);
    return () -> postFlushHooks.remove(hook);
  }

  /** Unregisters a previously registered post-scheduler flush hook. */
  public static void unregisterPostFlush(Runnable hook) {
    if (hook != null) {
      postFlushHooks.remove(hook);
    }
  }

  /** Clears all registered post-scheduler flush hooks (intended for test isolation). */
  public static void clearPostFlushes() {
    postFlushHooks.clear();
  }

  /** Executes one complete Overture robot loop: tunables, commands, then post-scheduler flushes. */
  public static void run() {
    TunableRegistry.update();
    CommandScheduler.getInstance().run();
    for (Runnable hook : postFlushHooks) {
      hook.run();
    }
  }
}
