// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

/**
 * Package-private hardware seam between OvertureLib's default mechanisms and physical/simulated
 * TalonFX actuators and optional single absolute CANcoders.
 *
 * <p>All Phoenix 6 vendor calls live behind {@link PhoenixMechanismIO}, allowing unit tests to
 * exercise every mechanism with deterministic in-memory fakes without loading Phoenix desktop
 * natives.
 */
interface MechanismIO extends AutoCloseable {
  /** Mutable per-loop sensor snapshot populated by {@link #updateInputs(Inputs)}. */
  final class Inputs {
    /**
     * Current mechanism position in mechanism units (meters for elevators, rotations otherwise).
     */
    public double positionMechanismUnits;

    /** Current mechanism velocity in mechanism units per second. */
    public double velocityMechanismUnitsPerSec;

    /** Applied leader motor voltage, in volts. */
    public double appliedVolts;

    /** Summed supply current across leader and all follower motors, in amps. */
    public double totalSupplyCurrentAmps;

    /** Peak stator current across leader and all follower motors, in amps. */
    public double maxStatorCurrentAmps;

    /** Peak device temperature across leader and all follower motors, in degrees Celsius. */
    public double maxTempCelsius;

    /** Whether the leader motor is responding on CAN. */
    public boolean leaderConnected = true;

    /** Whether every follower motor is responding on CAN. */
    public boolean allFollowersConnected = true;

    /** Whether the optional single absolute encoder (if present) is responding on CAN. */
    public boolean absoluteEncoderConnected = true;

    /** Optional single absolute encoder position in mechanism units ({@code NaN} if absent). */
    public double absoluteEncoderPositionUnits = Double.NaN;

    /** Creates an empty inputs snapshot with connected defaults. */
    Inputs() {}
  }

  /**
   * Refreshes all hardware status signals in a single batched call and populates {@code inputs}.
   *
   * @param inputs reusable snapshot object to populate
   */
  void updateInputs(Inputs inputs);

  /**
   * Commands open-loop voltage on the leader motor (followers track automatically).
   *
   * @param volts desired voltage output in volts
   */
  void setVoltage(double volts);

  /**
   * Commands open-loop voltage while bypassing software limits (used strictly during hard-stop
   * homing so a mechanism that booted above its physical zero stop can still reach the stop).
   *
   * @param volts desired homing voltage output in volts
   */
  void setVoltageIgnoringSoftLimits(double volts);

  /**
   * Commands direct closed-loop position with optional velocity and arbitrary voltage feedforwards.
   *
   * @param mechanismUnits target position in mechanism units
   * @param velocityUnitsPerSec target velocity feedforward in mechanism units per second
   * @param arbitraryFeedForwardVolts extra arbitrary feedforward in volts
   */
  void setPosition(
      double mechanismUnits, double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Commands profiled Motion Magic position with optional arbitrary voltage feedforward.
   *
   * @param mechanismUnits target position in mechanism units
   * @param arbitraryFeedForwardVolts extra arbitrary feedforward in volts
   */
  void setMotionMagicPosition(double mechanismUnits, double arbitraryFeedForwardVolts);

  /**
   * Commands dynamically scaled Motion Magic position without writing CAN configuration frames.
   *
   * @param mechanismUnits target position in mechanism units
   * @param cruiseVelocityUnitsPerSec dynamic cruise velocity in mechanism units per second
   * @param accelerationUnitsPerSec2 dynamic acceleration in mechanism units per second squared
   * @param jerkUnitsPerSec3 dynamic jerk in mechanism units per second cubed
   * @param arbitraryFeedForwardVolts extra arbitrary feedforward in volts
   */
  void setDynamicMotionMagicPosition(
      double mechanismUnits,
      double cruiseVelocityUnitsPerSec,
      double accelerationUnitsPerSec2,
      double jerkUnitsPerSec3,
      double arbitraryFeedForwardVolts);

  /**
   * Commands closed-loop velocity voltage with optional arbitrary voltage feedforward.
   *
   * @param velocityUnitsPerSec target velocity in mechanism units per second
   * @param arbitraryFeedForwardVolts extra arbitrary feedforward in volts
   */
  void setVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Commands Motion Magic ramped velocity voltage with optional arbitrary voltage feedforward.
   *
   * @param velocityUnitsPerSec target velocity in mechanism units per second
   * @param arbitraryFeedForwardVolts extra arbitrary feedforward in volts
   */
  void setMotionMagicVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts);

  /**
   * Seeds or resets the leader motor's internal sensor position in mechanism units.
   *
   * @param mechanismUnits known physical position in mechanism units
   */
  void setSensorPosition(double mechanismUnits);

  /**
   * Asynchronously applies a new total subsystem supply-current ceiling split evenly across all
   * motors in this mechanism.
   *
   * @param totalSubsystemAmps total subsystem supply current allowance in amps
   */
  void setSupplyCurrentLimitAmps(double totalSubsystemAmps);

  /**
   * Asynchronously switches neutral mode across all motors ({@code true} = Coast, {@code false} =
   * configured active neutral mode).
   *
   * @param coast {@code true} to enable Coast mode, {@code false} to restore active neutral mode
   */
  void setNeutralCoast(boolean coast);

  /**
   * Returns the total number of motors managed by this IO (leader plus followers).
   *
   * @return total motor count
   */
  int getMotorCount();

  /** Releases any hardware resources or alerts owned by this IO. */
  @Override
  void close();
}
