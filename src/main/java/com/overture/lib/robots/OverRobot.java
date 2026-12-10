// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.robots;

import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.TimedRobot;
import java.util.Objects;

/**
 * Base robot class replacing {@link TimedRobot} that automatically wires {@link OvertureLoop} into
 * every periodic tick.
 *
 * <p>{@link #robotPeriodic()} is {@code final} so robot projects cannot accidentally shadow {@link
 * OvertureLoop#run()} and break tunable updates, command scheduling, or zero-lag post-flush
 * hardware outputs. Override {@link #afterLoop()} for per-tick telemetry/dashboard updates that
 * should read the latest commands and flushed outputs, or {@link #beforeLoop()} for work that must
 * execute before {@link OvertureLoop} begins the tick.
 */
public class OverRobot extends TimedRobot {
  private final OvertureLoop loop;

  /**
   * Constructs an {@code OverRobot} running at the default 20 ms ({@code 50 Hz}) loop period and
   * backed by {@link OvertureLoop#defaultLoop()}.
   */
  protected OverRobot() {
    this(RobotConstants.kLoopTime, OvertureLoop.defaultLoop());
  }

  /**
   * Constructs an {@code OverRobot} running at a custom loop period and backed by {@link
   * OvertureLoop#defaultLoop()}.
   *
   * @param periodSeconds loop period in seconds
   */
  protected OverRobot(double periodSeconds) {
    this(periodSeconds, OvertureLoop.defaultLoop());
  }

  /**
   * Constructs an {@code OverRobot} running at a custom WPILib {@link Time} period and backed by
   * {@link OvertureLoop#defaultLoop()}.
   *
   * @param period loop period
   */
  protected OverRobot(Time period) {
    super(period);
    this.loop = OvertureLoop.defaultLoop();
  }

  /**
   * Constructs an {@code OverRobot} running at a custom WPILib {@link Frequency} and backed by
   * {@link OvertureLoop#defaultLoop()}.
   *
   * @param frequency loop frequency
   */
  protected OverRobot(Frequency frequency) {
    super(frequency);
    this.loop = OvertureLoop.defaultLoop();
  }

  /** Package-private constructor injecting an isolated {@link OvertureLoop} for unit tests. */
  OverRobot(double periodSeconds, OvertureLoop loop) {
    super(periodSeconds);
    this.loop = Objects.requireNonNull(loop, "loop");
  }

  /**
   * Returns the {@link OvertureLoop} instance executed by this robot every tick. Use this when
   * registering custom post-flush hooks tied to this robot's loop.
   *
   * @return owning {@link OvertureLoop}
   */
  protected final OvertureLoop getLoop() {
    return loop;
  }

  @Override
  public final void robotPeriodic() {
    beforeLoop();
    loop.executeCycle();
    afterLoop();
  }

  /**
   * Optional per-tick hook executed immediately before {@link OvertureLoop#executeCycle()} polls
   * tunables and runs scheduled commands. Override only when robot-level work must precede
   * subsystem periodic updates.
   */
  protected void beforeLoop() {}

  /**
   * Optional per-tick hook executed immediately after {@link OvertureLoop#executeCycle()} finishes
   * running commands and flushing hardware outputs. Override this for robot-level dashboard or
   * telemetry updates (for example {@code container.updateTelemetry()}).
   */
  protected void afterLoop() {}
}
