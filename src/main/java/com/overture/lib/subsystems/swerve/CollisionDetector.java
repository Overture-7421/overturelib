// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/**
 * Flags the robot being hit, following the method Orbit 1690 presented in 2024.
 *
 * <p>A collision is an impulse: it shows up for a loop or two and is gone before anything
 * downstream can react to it. So the trigger is held for a while afterwards, and the useful
 * question is not "am I being hit right now" but "have I been hit recently enough that I should not
 * trust where I think I am".
 *
 * <p>Note on the threshold. The original used the roboRIO's accelerometer and called anything over
 * 2 g a collision. A Pigeon 2 reports acceleration in g but saturates at 2, so that exact number
 * can never be exceeded on this sensor and a detector built on it would sit silent all match. Keep
 * the threshold below the rail. Hitting the rail is itself a hard collision, so nothing is lost
 * except knowing how hard.
 */
public class CollisionDetector {
  private final double thresholdGs;
  private final double holdSeconds;

  private double lastTriggerTimestamp = Double.NEGATIVE_INFINITY;
  private double lastAccelerationGs;

  /**
   * Constructs a collision detector with a trigger acceleration threshold and hold duration. Use
   * this in {@code DrivetrainDynamics} or a custom subsystem to detect impacts with walls or
   * opposing robots.
   *
   * @param thresholdGs acceleration magnitude that counts as a hit, in g. Keep it under 2 on a
   *     Pigeon 2, and above what the drivetrain can pull on its own (around 1.5 g separates impacts
   *     from hard driving)
   * @param holdSeconds how long the collision flag stays raised after a hit, in seconds
   */
  public CollisionDetector(double thresholdGs, double holdSeconds) {
    this.thresholdGs = thresholdGs;
    this.holdSeconds = holdSeconds;
  }

  /**
   * Feeds the detector a new planar acceleration reading and updates its hold timer. Call once per
   * control loop with the robot's measured horizontal acceleration magnitude in {@code g}.
   *
   * @param accelerationGs magnitude of the acceleration in the floor plane, in g
   * @param timestampSeconds the current time, in seconds
   * @return {@code true} if a collision is currently active or still within the hold window
   */
  public boolean update(double accelerationGs, double timestampSeconds) {
    lastAccelerationGs = accelerationGs;

    if (accelerationGs >= thresholdGs) {
      lastTriggerTimestamp = timestampSeconds;
    }

    return isColliding(timestampSeconds);
  }

  /**
   * Returns whether a collision trigger is still being held at {@code timestampSeconds}. Use this
   * when deciding whether to pause grip estimation, re-anchor velocity setpoints, or delay delicate
   * scoring actions right after an impact.
   *
   * @param timestampSeconds the current time, in seconds
   * @return {@code true} while the collision flag is raised
   */
  public boolean isColliding(double timestampSeconds) {
    return timestampSeconds - lastTriggerTimestamp < holdSeconds;
  }

  /**
   * Returns the last acceleration magnitude passed to {@link #update(double, double)}. Use this for
   * logging peak impacts or tuning {@code thresholdGs}.
   *
   * @return the last acceleration magnitude, in g
   */
  public double getLastAccelerationGs() {
    return lastAccelerationGs;
  }
}
