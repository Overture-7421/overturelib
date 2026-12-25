// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.gamepads;

import com.overture.lib.utils.Logging;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.Trigger;
import org.wpilib.util.Alert;

/**
 * A button console with connection telemetry.
 *
 * <p>Only buttons are exposed, because that is all a console is used for. WPILib 2027 made {@link
 * CommandGenericHID} final, so this wraps one instead of extending it.
 */
public class OverConsole {
  private final CommandGenericHID hid;

  private final Alert isConnectedAlert;

  /**
   * Constructs an {@code OverConsole} on the given Driver Station USB port and creates a
   * disconnection alert under the {@code "Controllers"} group. Use this in {@code RobotContainer}
   * when setting up an operator button board.
   *
   * @param port the Driver Station port index the button box is plugged into (0-5)
   */
  public OverConsole(int port) {
    hid = new CommandGenericHID(port);
    isConnectedAlert =
        new Alert(
            "Controllers",
            "Console-" + port,
            "Console " + port + " is not connected",
            Alert.Level.MEDIUM);
  }

  /**
   * Returns a command-based {@link Trigger} bound to a 1-based raw button number on the console.
   * Use this in {@code RobotContainer} to bind console buttons to subsystem commands such as
   * intake, scoring, or preset positions.
   *
   * @param button the 1-based raw button number shown in the Driver Station USB tab
   * @return a {@link Trigger} that is active while that button is pressed
   */
  public Trigger button(int button) {
    return hid.button(button);
  }

  /**
   * Returns whether the button console is currently plugged in and detected by the Driver Station.
   * Use this if robot code needs to guard or fall back when the operator console is unplugged.
   *
   * @return {@code true} if the console is connected to the Driver Station
   */
  public boolean isConnected() {
    return hid.isConnected();
  }

  /**
   * Updates the Driver Station disconnection alert and logs the connection state to {@code
   * /Controllers/ConsolePad-<port>/IsConnected}. Call this once per robot period in {@code
   * Robot.robotPeriodic()} so missing controllers show up before a match.
   */
  public void updateTelemetry() {
    isConnectedAlert.set(!isConnected());

    Logging.logBoolean(
        "/Controllers/ConsolePad-" + hid.getHID().getPort() + "/IsConnected", isConnected());
  }
}
