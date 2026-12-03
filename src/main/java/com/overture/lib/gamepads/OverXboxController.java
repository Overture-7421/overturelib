// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.gamepads;

import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** An Xbox controller with deadzone filtering, combined-button triggers and telemetry. */
public class OverXboxController extends CommandXboxController {
  private final double stickDeadzone;
  private final double triggerDeadzone;

  private final Alert isConnectedAlert;

  /**
   * Constructs an OverXboxController.
   *
   * @param port the driver station port the controller is plugged into
   * @param stickDeadzone the deadzone applied to the sticks
   * @param triggerDeadzone the threshold at which a trigger counts as pressed
   */
  public OverXboxController(int port, double stickDeadzone, double triggerDeadzone) {
    super(port);
    this.stickDeadzone = stickDeadzone;
    this.triggerDeadzone = triggerDeadzone;
    this.isConnectedAlert =
        new Alert(
            "Controllers",
            "Xbox Controller " + port + " is not connected",
            Alert.AlertType.kWarning);
  }

  /**
   * Returns the twist commanded by the triggers, counter-clockwise positive.
   *
   * @return the twist, from -1 to 1
   */
  public double getTwist() {
    // Takes into account counter-clockwise twist as positive and clockwise twist as negative
    double right = getRightTriggerAxis();
    double left = getLeftTriggerAxis();
    return left - right;
  }

  /**
   * Returns the direction the left stick points in.
   *
   * @return the left stick direction, or zero when the stick is centered
   */
  public Rotation2d getLeftStickDirection() {
    return radialStickDirection(-getLeftY(), -getLeftX());
  }

  /**
   * Returns the direction the right stick points in.
   *
   * @return the right stick direction, or zero when the stick is centered
   */
  public Rotation2d getRightStickDirection() {
    return radialStickDirection(-getRightY(), -getRightX());
  }

  /**
   * Returns the alliance-aware field-oriented 2D right-stick vector (in {@code [-1, 1]^2}), where
   * {@code +X} is blue-to-red upfield and {@code +Y} is blue-left (matching field-oriented drive).
   *
   * @return field-oriented 2D right-stick vector
   */
  public Translation2d getFieldOrientedRightStick() {
    double alliance = UtilityFunctions.isRedAlliance() ? -1.0 : 1.0;
    return new Translation2d(alliance * -getRightY(), alliance * -getRightX());
  }

  private Rotation2d radialStickDirection(double x, double y) {
    if (Math.hypot(x, y) < stickDeadzone) {
      return Rotation2d.kZero;
    }
    return new Rotation2d(x, y);
  }

  /**
   * Returns a trigger for the left bumper being pressed on its own.
   *
   * @return the trigger
   */
  public Trigger leftBumperOnly() {
    return leftBumper().and(rightBumper().negate());
  }

  /**
   * Returns a trigger for the right bumper being pressed on its own.
   *
   * @return the trigger
   */
  public Trigger rightBumperOnly() {
    return rightBumper().and(leftBumper().negate());
  }

  /**
   * Returns a trigger for both bumpers being pressed together.
   *
   * @return the trigger
   */
  public Trigger bothBumpers() {
    return rightBumper().and(leftBumper());
  }

  /**
   * Returns a trigger for the left trigger being pulled on its own.
   *
   * @return the trigger
   */
  public Trigger leftTriggerOnly() {
    return leftTrigger(triggerDeadzone).and(rightTrigger(triggerDeadzone).negate());
  }

  /**
   * Returns a trigger for the right trigger being pulled on its own.
   *
   * @return the trigger
   */
  public Trigger rightTriggerOnly() {
    return rightTrigger(triggerDeadzone).and(leftTrigger(triggerDeadzone).negate());
  }

  /**
   * Returns a trigger for both triggers being pulled together.
   *
   * @return the trigger
   */
  public Trigger bothTriggers() {
    return leftTrigger(triggerDeadzone).and(rightTrigger(triggerDeadzone));
  }

  /**
   * Sets symmetric controller rumble intensity immediately ({@code 0.0} stops rumble).
   *
   * @param intensity rumble intensity in {@code [0, 1]}
   */
  public void setRumble(double intensity) {
    double clamped = MathUtil.clamp(intensity, 0.0, 1.0);
    getHID().setRumble(GenericHID.RumbleType.kLeftRumble, clamped);
    getHID().setRumble(GenericHID.RumbleType.kRightRumble, clamped);
  }

  /**
   * Returns a command that rumbles the controller.
   *
   * @param intensity the rumble intensity, from 0 to 1
   * @return the command
   */
  public Command getRumbleCommand(double intensity) {
    // startEnd stops rumble automatically when the button is released or the command is
    // interrupted.
    return Commands.startEnd(() -> setRumble(intensity), () -> setRumble(0.0));
  }

  /**
   * Returns whether the controller is plugged in.
   *
   * @return true if the controller is connected
   */
  public boolean isConnected() {
    return getHID().isConnected();
  }

  /** Publishes the connection state of the controller. */
  public void updateTelemetry() {
    isConnectedAlert.set(!isConnected());

    // In 2027 getHID() is the CommandGenericHID, and the raw GenericHID sits one level below it.
    Logging.logBoolean(
        "/Controllers/XboxController-" + getHID().getPort() + "/IsConnected", isConnected());
  }
}
