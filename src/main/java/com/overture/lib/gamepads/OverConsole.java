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
   * Constructs an OverConsole.
   *
   * @param port the driver station port the console is plugged into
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
   * Returns a trigger for a button.
   *
   * @param button the raw button number
   * @return the trigger
   */
  public Trigger button(int button) {
    return hid.button(button);
  }

  /**
   * Returns whether the console is plugged in.
   *
   * @return true if the console is connected
   */
  public boolean isConnected() {
    return hid.isConnected();
  }

  /** Publishes the connection state of the console. Call this once per robot period. */
  public void updateTelemetry() {
    isConnectedAlert.set(!isConnected());

    Logging.logBoolean(
        "/Controllers/ConsolePad-" + hid.getHID().getPort() + "/IsConnected", isConnected());
  }
}
