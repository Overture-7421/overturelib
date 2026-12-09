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
   * Constructs an {@code OverXboxController} with stick and trigger deadzones and creates a
   * disconnection alert under the {@code "Controllers"} group. Use this in {@code RobotContainer}
   * for driver or operator Xbox controllers.
   *
   * @param port the Driver Station port index the controller is plugged into (0-5)
   * @param stickDeadzone radial deadzone in {@code [0, 1]} below which stick direction methods
   *     return {@link Rotation2d#kZero}
   * @param triggerDeadzone threshold in {@code [0, 1]} at which trigger-based button helpers
   *     ({@link #leftTriggerOnly()}, {@link #rightTriggerOnly()}, {@link #bothTriggers()}) activate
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
   * Returns the combined rotation command from the analog triggers ({@code leftTrigger -
   * rightTrigger}), counter-clockwise positive (WPILib standard). Use this for trigger-based
   * turning schemes where the left trigger turns left and the right trigger turns right.
   *
   * @return net twist command in {@code [-1.0, 1.0]}, positive counter-clockwise
   */
  public double getTwist() {
    // Takes into account counter-clockwise twist as positive and clockwise twist as negative
    double right = getRightTriggerAxis();
    double left = getLeftTriggerAxis();
    return left - right;
  }

  /**
   * Returns the angle the left thumbstick is pointing in (up = {@code 0 deg}, left = {@code +90
   * deg}, right = {@code -90 deg}), or {@link Rotation2d#kZero} inside {@code stickDeadzone}. Use
   * this when a command needs the driver's left-stick pointing direction as a heading.
   *
   * @return the left stick direction, or {@link Rotation2d#kZero} when inside the stick deadzone
   */
  public Rotation2d getLeftStickDirection() {
    return radialStickDirection(-getLeftY(), -getLeftX());
  }

  /**
   * Returns the angle the right thumbstick is pointing in (up = {@code 0 deg}, left = {@code +90
   * deg}, right = {@code -90 deg}), or {@link Rotation2d#kZero} inside {@code stickDeadzone}. Use
   * this for snap-to-heading driving, such as passing it to {@code SwerveChassis.aimAt(...)}.
   *
   * @return the right stick direction, or {@link Rotation2d#kZero} when inside the stick deadzone
   */
  public Rotation2d getRightStickDirection() {
    return radialStickDirection(-getRightY(), -getRightX());
  }

  /**
   * Returns the alliance-aware 2D field-oriented right-stick vector in {@code [-1, 1]^2}, where
   * {@code +X} points away from the blue wall and {@code +Y} points toward blue left (automatically
   * negated on Red). Use this for field-relative directional inputs like {@code
   * SwerveChassis.dodge(...)}.
   *
   * @return field-oriented 2D right-stick vector in {@code [-1, 1]^2}
   */
  public Translation2d getFieldOrientedRightStick() {
    double alliance = UtilityFunctions.isRedAlliance() ? -1.0 : 1.0;
    return new Translation2d(alliance * -getRightY(), alliance * -getRightX());
  }

  /** Converts a 2D stick vector into a heading when magnitude exceeds {@link #stickDeadzone}. */
  private Rotation2d radialStickDirection(double x, double y) {
    if (GamepadMath.radialMagnitude(x, y) < stickDeadzone) {
      return Rotation2d.kZero;
    }
    return new Rotation2d(x, y);
  }

  /**
   * Returns a trigger active only when the left bumper is pressed and the right bumper is released.
   * Use this instead of {@link #leftBumper()} when {@link #bothBumpers()} is also bound so pressing
   * both bumpers does not accidentally fire the left-bumper action.
   *
   * @return a trigger active when only the left bumper is pressed
   */
  public Trigger leftBumperOnly() {
    return leftBumper().and(rightBumper().negate());
  }

  /**
   * Returns a trigger active only when the right bumper is pressed and the left bumper is released.
   * Use this instead of {@link #rightBumper()} when {@link #bothBumpers()} is also bound so
   * single-bumper and two-bumper actions do not conflict.
   *
   * @return a trigger active when only the right bumper is pressed
   */
  public Trigger rightBumperOnly() {
    return rightBumper().and(leftBumper().negate());
  }

  /**
   * Returns a trigger active when both the left and right bumpers are pressed simultaneously. Use
   * this for chorded driver actions (such as locking wheels into X mode or resetting a mechanism)
   * without giving up single-bumper bindings.
   *
   * @return a trigger active when both bumpers are pressed together
   */
  public Trigger bothBumpers() {
    return rightBumper().and(leftBumper());
  }

  /**
   * Returns a trigger active only when the left trigger exceeds {@code triggerDeadzone} and the
   * right trigger does not. Use this when {@link #bothTriggers()} has its own binding so pulling
   * both triggers does not also run the left-trigger command.
   *
   * @return a trigger active when only the left analog trigger is pulled
   */
  public Trigger leftTriggerOnly() {
    return leftTrigger(triggerDeadzone).and(rightTrigger(triggerDeadzone).negate());
  }

  /**
   * Returns a trigger active only when the right trigger exceeds {@code triggerDeadzone} and the
   * left trigger does not. Use this when {@link #bothTriggers()} has its own binding so pulling
   * both triggers does not also run the right-trigger command.
   *
   * @return a trigger active when only the right analog trigger is pulled
   */
  public Trigger rightTriggerOnly() {
    return rightTrigger(triggerDeadzone).and(leftTrigger(triggerDeadzone).negate());
  }

  /**
   * Returns a trigger active when both analog triggers are pulled past {@code triggerDeadzone}
   * simultaneously. Use this for a third trigger action (such as ejecting or overriding) alongside
   * {@link #leftTriggerOnly()} and {@link #rightTriggerOnly()}.
   *
   * @return a trigger active when both analog triggers are pulled together
   */
  public Trigger bothTriggers() {
    return leftTrigger(triggerDeadzone).and(rightTrigger(triggerDeadzone));
  }

  /**
   * Sets both left and right rumble motors immediately to the same intensity (clamped to {@code
   * [0.0, 1.0]}); pass {@code 0.0} to stop. Use this inside commands or callbacks (like dodge
   * feedback) that dynamically vary rumble strength each loop.
   *
   * @param intensity symmetric rumble strength in {@code [0.0, 1.0]}
   */
  public void setRumble(double intensity) {
    double clamped = MathUtil.clamp(intensity, 0.0, 1.0);
    getHID().setRumble(GenericHID.RumbleType.kLeftRumble, clamped);
    getHID().setRumble(GenericHID.RumbleType.kRightRumble, clamped);
  }

  /**
   * Returns a command that rumbles both motors while scheduled and automatically stops rumbling
   * when ended or interrupted. Use this with {@code .withTimeout(...)} on a trigger to alert the
   * driver when a game piece is intaked, a shot is lined up, or endgame begins.
   *
   * @param intensity symmetric rumble strength in {@code [0.0, 1.0]}
   * @return a command that holds the requested rumble until cancelled or ended
   */
  public Command getRumbleCommand(double intensity) {
    // startEnd stops rumble automatically when the button is released or the command is
    // interrupted.
    return Commands.startEnd(() -> setRumble(intensity), () -> setRumble(0.0));
  }

  /**
   * Returns whether this Xbox controller is currently connected to the Driver Station. Use this if
   * robot code needs to check controller presence before reading inputs or switching control modes.
   *
   * @return {@code true} if the controller is connected
   */
  public boolean isConnected() {
    return getHID().isConnected();
  }

  /**
   * Updates the Driver Station disconnection alert and logs the connection state to {@code
   * /Controllers/XboxController-<port>/IsConnected}. Call this once per robot period in {@code
   * Robot.robotPeriodic()} so an unplugged gamepad is caught immediately.
   */
  public void updateTelemetry() {
    isConnectedAlert.set(!isConnected());

    // In 2027 getHID() is the CommandGenericHID, and the raw GenericHID sits one level below it.
    Logging.logBoolean(
        "/Controllers/XboxController-" + getHID().getPort() + "/IsConnected", isConnected());
  }
}
