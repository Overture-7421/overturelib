// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.motorcontrollers;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.overture.lib.utils.PhoenixUtil;
import org.wpilib.util.Alert;

/**
 * A TalonFX that applies a {@link TalonFXConfiguration} when it is built.
 *
 * <p>Everything about the motor is set in that configuration: gear ratios, gains, Motion Magic,
 * current limits, the neutral mode, the feedback sensor. Build it once, pass it in, and drive the
 * motor with Phoenix control requests.
 */
public class OverTalonFX extends TalonFX {
  private final Alert isConnectedAlert;
  private final Alert configFailedAlert;
  private final boolean configApplied;

  /**
   * Constructs an {@code OverTalonFX}, applies {@code config} to the motor controller with bounded
   * retries, and registers high-priority disconnection and configuration-failure alerts under
   * {@code "Devices"}. Use this in mechanism subsystems (shooter, elevator, intake, arm) instead of
   * raw {@link TalonFX} so every motor is configured reliably up front and monitored for faults.
   *
   * <p>The configuration object is only read, so one {@link TalonFXConfiguration} may be reused
   * across several identical motors.
   *
   * @param config the full Phoenix 6 configuration to apply at startup
   * @param id the CAN device ID of the TalonFX
   * @param bus the CAN bus the TalonFX lives on
   */
  public OverTalonFX(TalonFXConfiguration config, int id, CANBus bus) {
    super(id, bus);

    String busLabel = PhoenixUtil.formatBusLabel(bus);
    isConnectedAlert =
        new Alert(
            "Devices",
            "Motor-" + id + busLabel,
            "Motor " + id + busLabel + " is not connected",
            Alert.Level.HIGH);
    configFailedAlert =
        new Alert(
            "Devices",
            "MotorConfig-" + id + busLabel,
            "Motor " + id + busLabel + " failed to apply configuration",
            Alert.Level.HIGH);
    configApplied =
        PhoenixUtil.applyWithAlert(
            PhoenixUtil.kDefaultBootAttempts,
            () -> getConfigurator().apply(config),
            configFailedAlert,
            "Motor " + id + busLabel);
  }

  /**
   * Returns whether this motor accepted its startup {@link TalonFXConfiguration}. When {@code
   * false}, a high-priority Driver Station alert is latched under {@code "Devices"}.
   *
   * @return {@code true} if startup configuration succeeded within the retry budget
   */
  public boolean isConfigApplied() {
    return configApplied;
  }

  @Override
  public void close() {
    isConnectedAlert.close();
    configFailedAlert.close();
    super.close();
  }

  /**
   * Commands this TalonFX to follow another TalonFX on the same CAN bus. Call this once during
   * subsystem construction for mechanically linked dual-motor mechanisms such as an elevator,
   * climber, or dual-motor flywheel.
   *
   * @param masterID the CAN device ID of the leader TalonFX to follow
   * @param inverted {@code true} if this motor must spin opposite to the leader, {@code false} to
   *     spin in the same direction
   */
  public void setFollow(int masterID, boolean inverted) {
    setControl(
        new Follower(
            masterID, inverted ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
  }

  /**
   * Sets the CAN publish frequency of this motor's position status signal. Use this during
   * subsystem setup to speed up position updates on fast closed-loop mechanisms (for example,
   * 100-200 Hz on an arm or turret) or slow them down on open-loop rollers to save CAN bandwidth.
   *
   * @param frequencyHz desired update rate in hertz
   */
  public void setPositionUpdateFrequency(double frequencyHz) {
    getPosition().setUpdateFrequency(frequencyHz);
  }

  /**
   * Sets the CAN publish frequency of this motor's velocity status signal. Use this during
   * subsystem setup when a flywheel, indexer, or shooter needs faster velocity feedback (or lower
   * traffic on slow mechanisms).
   *
   * @param frequencyHz desired update rate in hertz
   */
  public void setVelocityUpdateFrequency(double frequencyHz) {
    getVelocity().setUpdateFrequency(frequencyHz);
  }

  /**
   * Checks whether this TalonFX is responding on CAN and updates its Driver Station disconnection
   * alert. Call this in your subsystem's {@code periodic()} method so a loose CAN wire is flagged
   * before a match.
   */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }
}
