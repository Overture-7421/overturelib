// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.motorcontrollers;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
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

  /**
   * Constructs an OverTalonFX and applies the given configuration.
   *
   * <p>The configuration is only read, so one configuration may be reused across several motors.
   *
   * @param config the configuration to apply
   * @param id the CAN id of the TalonFX
   * @param bus the CAN bus the TalonFX lives on
   */
  public OverTalonFX(TalonFXConfiguration config, int id, CANBus bus) {
    super(id, bus);

    getConfigurator().apply(config);

    String busLabel = (bus != null && !bus.getName().isEmpty()) ? ("@" + bus.getName()) : "";
    isConnectedAlert =
        new Alert(
            "Devices",
            "Motor-" + id + busLabel,
            "Motor " + id + busLabel + " is not connected",
            Alert.Level.HIGH);
  }

  /**
   * Sets this TalonFX to follow another TalonFX.
   *
   * @param masterID the device id of the TalonFX to follow
   * @param inverted whether this motor opposes the direction of the leader
   */
  public void setFollow(int masterID, boolean inverted) {
    setControl(
        new Follower(
            masterID, inverted ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
  }

  /**
   * Sets the update frequency of the position signal.
   *
   * @param frequencyHz the frequency, in hertz
   */
  public void setPositionUpdateFrequency(double frequencyHz) {
    getPosition().setUpdateFrequency(frequencyHz);
  }

  /**
   * Sets the update frequency of the velocity signal.
   *
   * @param frequencyHz the frequency, in hertz
   */
  public void setVelocityUpdateFrequency(double frequencyHz) {
    getVelocity().setUpdateFrequency(frequencyHz);
  }

  /** Raises the disconnection alert when the device stops responding. */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }
}
