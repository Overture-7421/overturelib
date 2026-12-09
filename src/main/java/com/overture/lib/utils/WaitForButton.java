// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import com.overture.lib.gamepads.OverConsole;
import com.overture.lib.gamepads.OverXboxController;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGenericHID;

/** Commands that block until a raw button is pressed. */
public final class WaitForButton {
  /** Utility class; not instantiable. */
  private WaitForButton() {}

  /**
   * Returns a command that waits until the given raw button on an {@link OverXboxController} is
   * pressed. Use this inside a sequential command (such as a semi-auto scoring routine or pit test
   * checklist) when you want to pause until the driver confirms the next step.
   *
   * @param gamepad the controller to watch
   * @param buttonNumber the 1-based raw button number
   * @return a command that finishes once that button reads pressed
   */
  public static Command waitForButton(OverXboxController gamepad, int buttonNumber) {
    return waitForButton(gamepad.getHID(), buttonNumber);
  }

  /**
   * Returns a command that waits until the given raw button on an {@link OverConsole} is pressed.
   * Use this in multi-step operator sequences that pause for confirmation on the button board.
   *
   * @param console the console to watch
   * @param buttonNumber the 1-based raw button number
   * @return a command that finishes once that button reads pressed
   */
  public static Command waitForButton(OverConsole console, int buttonNumber) {
    return Commands.waitUntil(console.button(buttonNumber));
  }

  /**
   * Returns a command that waits until the given raw button on any {@link CommandGenericHID} is
   * pressed. Use this when pausing a command sequence on a custom joystick or generic HID device.
   *
   * @param gamepad the HID to watch
   * @param buttonNumber the 1-based raw button number
   * @return a command that finishes once that button reads pressed
   */
  public static Command waitForButton(CommandGenericHID gamepad, int buttonNumber) {
    return Commands.waitUntil(() -> gamepad.getHID().getRawButton(buttonNumber));
  }
}
