// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Internal hardware abstraction (an <em>IO seam</em>) sitting between OvertureLib's mechanism logic
 * and real Phoenix 6 TalonFX / CANcoder hardware.
 *
 * <p>On the real robot and in full simulator runs, {@link PhoenixMechanismIO} implements this
 * interface. In fast desktop unit tests, an in-memory fake implements it instead so every mechanism
 * can be tested without real motors or vendor native libraries.
 */
interface MechanismIO extends AutoCloseable {
  /**
   * Reusable bundle of sensor readings filled in once every 20 ms tick by {@link #updateInputs}.
   */
  final class Inputs {
    /**
     * Current mechanism position in mechanism units (meters for elevators, full rotations for arms,
     * turrets, flywheels, and rollers).
     */
    public double positionMechanismUnits;

    /** Current mechanism speed in mechanism units per second (m/s or rotations/s). */
    public double velocityMechanismUnitsPerSec;

    /** Voltage currently being sent to the leader motor, in volts. */
    public double appliedVolts;

    /**
     * Total battery (supply) current drawn by leader plus all follower motors combined, in amps.
     */
    public double totalSupplyCurrentAmps;

    /** Highest motor-winding (stator) current among leader and follower motors, in amps. */
    public double maxStatorCurrentAmps;

    /** Highest controller temperature among leader and follower motors, in degrees Celsius. */
    public double maxTempCelsius;

    /** {@code true} while the leader motor is talking normally over the CAN bus. */
    public boolean leaderConnected = true;

    /** {@code true} while every follower motor is talking normally over the CAN bus. */
    public boolean allFollowersConnected = true;

    /** {@code true} while the optional single absolute CANcoder (if wired) is talking on CAN. */
    public boolean absoluteEncoderConnected = true;

    /** Optional single CANcoder angle in mechanism units ({@code NaN} when none is attached). */
    public double absoluteEncoderPositionUnits = Double.NaN;

    /** Creates a blank sensor snapshot defaulting all devices to connected. */
    Inputs() {}
  }

  /**
   * Reads all motor and encoder signals in one batched CAN call and copies them into {@code
   * inputs}.
   *
   * @param inputs reusable snapshot object to fill in
   */
  void updateInputs(Inputs inputs);

  /**
   * Commands <em>open-loop</em> voltage (sends raw volts directly without PID feedback) to the
   * leader motor; followers mirror automatically.
   *
   * @param volts desired voltage output in volts
   */
  void setVoltage(double volts);

  /**
   * Commands open-loop voltage while temporarily bypassing <em>software limit switches</em> (used
   * only during hard-stop homing so a mechanism that booted above its physical zero stop can still
   * reach the stop).
   *
   * @param volts gentle homing voltage in volts
   */
  void setVoltageIgnoringSoftLimits(double volts);

  /**
   * Commands direct <em>closed-loop</em> position control (PID + optional target velocity and extra
   * arbitrary feedforward volts) without a Motion Magic ramp.
   *
   * @param mechanismUnits target position in mechanism units
   * @param velocityUnitsPerSec target velocity feedforward in mechanism units per second
   * @param arbitraryFeedForwardVolts extra voltage added on top of PID and normal feedforward
   */
  void setPosition(
      double mechanismUnits, double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Commands <em>Motion Magic</em> smooth speed-profiled position control with optional extra
   * arbitrary feedforward volts.
   *
   * @param mechanismUnits target position in mechanism units
   * @param arbitraryFeedForwardVolts extra voltage added on top of the Motion Magic output
   */
  void setMotionMagicPosition(double mechanismUnits, double arbitraryFeedForwardVolts);

  /**
   * Commands <em>Dynamic Motion Magic</em> position control with custom speed, acceleration, and
   * jerk limits for this move only -- without sending slow blocking CAN configuration writes.
   *
   * @param mechanismUnits target position in mechanism units
   * @param cruiseVelocityUnitsPerSec temporary top cruising speed in mechanism units per second
   * @param accelerationUnitsPerSec2 temporary acceleration in mechanism units per second squared
   * @param jerkUnitsPerSec3 temporary jerk (S-curve smoothing) in mechanism units per second cubed
   * @param arbitraryFeedForwardVolts extra voltage added on top of the profile output
   */
  void setDynamicMotionMagicPosition(
      double mechanismUnits,
      double cruiseVelocityUnitsPerSec,
      double accelerationUnitsPerSec2,
      double jerkUnitsPerSec3,
      double arbitraryFeedForwardVolts);

  /**
   * Commands direct <em>closed-loop</em> velocity control (holds a target spin speed using PID and
   * velocity feedforward).
   *
   * @param velocityUnitsPerSec target speed in mechanism units per second
   * @param arbitraryFeedForwardVolts extra voltage added on top of the velocity controller
   */
  void setVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Commands <em>Motion Magic Velocity</em> control, which ramps smoothly up or down to {@code
   * velocityUnitsPerSec} at the configured acceleration limit to reduce belt/gear shock.
   *
   * @param velocityUnitsPerSec target speed in mechanism units per second
   * @param arbitraryFeedForwardVolts extra voltage added on top of the ramped velocity output
   */
  void setMotionMagicVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Tells the leader motor controller to treat its current physical shaft angle as {@code
   * mechanismUnits} (used when zeroing, homing, or seeding from absolute encoders).
   *
   * @param mechanismUnits known true physical position in mechanism units
   */
  void setSensorPosition(double mechanismUnits);

  /**
   * Queues a non-blocking update to the total battery (supply) current limit split evenly across
   * all motors in this mechanism.
   *
   * @param totalSubsystemAmps total supply current budget for the whole mechanism, in amps
   */
  void setSupplyCurrentLimitAmps(double totalSubsystemAmps);

  /**
   * Queues a non-blocking switch between Coast mode ({@code true}, free-spinning while disabled)
   * and the mechanism's normal active neutral mode ({@code false}).
   *
   * @param coast {@code true} for Coast mode, {@code false} to restore configured neutral mode
   */
  void setNeutralCoast(boolean coast);

  /**
   * Returns how many motors (leader plus followers) this IO controls.
   *
   * @return total motor count
   */
  int getMotorCount();

  /** Closes owned motors, encoders, and alerts cleanly. */
  @Override
  void close();
}
