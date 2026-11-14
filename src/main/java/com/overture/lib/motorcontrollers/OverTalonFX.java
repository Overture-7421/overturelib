// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.motorcontrollers;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.util.Alert;

/** A TalonFX preconfigured from a {@link TalonFXConfiguration}. */
public class OverTalonFX extends TalonFX {
  private final TalonFXConfiguration ctreConfig;

  private final Alert isConnectedAlert =
      new Alert("Devices", "TalonFX is not connected", Alert.Level.HIGH);

  /**
   * Constructs an OverTalonFX and applies the given configuration.
   *
   * <p>The configuration is cloned, matching the C++ which took and stored this struct by value.
   * {@link TalonFXConfiguration#clone()} is a deep copy down to the gain slots, so one
   * configuration may be re-stamped across several motors without a later edit reaching back into
   * an already built one.
   *
   * @param config the configuration to apply
   * @param id the CAN id of the TalonFX
   * @param bus the CAN bus the TalonFX lives on
   */
  public OverTalonFX(TalonFXConfiguration config, int id, CANBus bus) {
    super(id, bus);
    this.ctreConfig = config.clone();

    // Aplicar la configuracion
    getConfigurator().apply(ctreConfig);

    isConnectedAlert.setText("Motor " + id + " is not connected");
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
   * Returns the underlying CTRE configuration.
   *
   * @return the TalonFX configuration
   */
  public TalonFXConfiguration getCTREConfig() {
    return ctreConfig;
  }

  /**
   * Configures the software limit switches of the TalonFX. Writes the software limit switch
   * configs.
   *
   * @param configs the software limit switch configuration
   */
  public void configureSoftwareLimitSwitch(SoftwareLimitSwitchConfigs configs) {
    // Cloned for the same reason as the slot 0 gains: the C++ took this parameter
    // by value.
    ctreConfig.withSoftwareLimitSwitch(configs.clone());
    getConfigurator().apply(ctreConfig.SoftwareLimitSwitch);
  }

  /**
   * Makes the closed loop take the shortest path across the rotation wrap point. Writes the closed
   * loop general configs.
   */
  public void setContinuousWrap() {
    ctreConfig.ClosedLoopGeneral.ContinuousWrap = true;
    getConfigurator().apply(ctreConfig.ClosedLoopGeneral);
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
