// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.gamepads;

import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;

/** A button console with connection telemetry. */
public class OverConsole extends CommandGenericHID {
  private final Alert isConnectedAlert =
      new Alert("Controllers", "Console is not connected", Alert.AlertType.kWarning);

  /**
   * Constructs an {@code OverConsole} on the given Driver Station USB port and creates a
   * disconnection alert under the {@code "Controllers"} group. Use this in {@code RobotContainer}
   * when setting up an operator button board.
   *
   * @param port the Driver Station port index the button box is plugged into (0-5)
   */
  public OverConsole(int port) {
    super(port);
  }

  /**
   * Updates the Driver Station disconnection alert and logs the connection state to {@code
   * /Controllers/ConsolePad-<port>/IsConnected}. Call this once per robot period in {@code
   * Robot.robotPeriodic()} so missing controllers show up before a match.
   */
  public void updateTelemetry() {
    isConnectedAlert.set(!isConnected());

    Logging.logBoolean(
        "/Controllers/ConsolePad-" + getHID().getPort() + "/IsConnected", isConnected());
  }
}
