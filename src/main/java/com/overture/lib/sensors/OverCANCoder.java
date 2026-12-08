// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import org.wpilib.util.Alert;

/** A CANcoder preconfigured from a {@link CanCoderConfig}. */
public class OverCANCoder extends CANcoder {
  private final CANcoderConfiguration canCoderConfiguration = new CANcoderConfiguration();

  private final Alert isConnectedAlert;

  /**
   * Constructs an {@code OverCANCoder}, applies the magnet sensor settings from {@code config}, and
   * registers a disconnection alert under {@code "Devices"}. Use this in a subsystem that tracks an
   * absolute mechanism angle (such as a turret, arm, or wrist).
   *
   * @param config the CANcoder ID, offset, direction, and discontinuity configuration
   * @param bus the CAN bus the CANcoder lives on
   */
  public OverCANCoder(CanCoderConfig config, CANBus bus) {
    super(config.CanCoderId, bus);

    canCoderConfiguration.MagnetSensor.withAbsoluteSensorDiscontinuityPoint(
        config.absoluteDiscontinuityPoint);
    canCoderConfiguration.MagnetSensor.withMagnetOffset(config.Offset);
    canCoderConfiguration.MagnetSensor.withSensorDirection(config.SensorDirection);

    getConfigurator().apply(canCoderConfiguration);

    String busLabel = (bus != null && !bus.getName().isEmpty()) ? ("@" + bus.getName()) : "";
    isConnectedAlert =
        new Alert(
            "Devices",
            "CANCoder-" + config.CanCoderId + busLabel,
            "CANCoder " + config.CanCoderId + busLabel + " is not connected",
            Alert.Level.MEDIUM);
  }

  /**
   * Returns the Phoenix 6 {@link CANcoderConfiguration} that was applied to this device. Use this
   * if you need to inspect or tweak the applied magnet sensor settings at runtime.
   *
   * @return the applied CANcoder configuration
   */
  public CANcoderConfiguration getConfiguration() {
    return canCoderConfiguration;
  }

  /**
   * Checks whether this CANcoder is responding on CAN and updates its Driver Station disconnection
   * alert. Call this in the owning subsystem's {@code periodic()} method to catch disconnected
   * absolute encoders early.
   */
  public void updateConnectionAlert() {
    isConnectedAlert.set(!isConnected());
  }
}
