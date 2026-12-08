// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.leds.effects;

import com.overture.lib.subsystems.leds.LedsManager;
import edu.wpi.first.wpilibj.AddressableLEDBufferView;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;

/** Pulses a strip between off and a solid color on a cosine curve. */
public class BlinkEffect extends Command {
  private final AddressableLEDBufferView ledStrip;
  private final Color8Bit color;
  private final double period;
  private double startTime;

  /**
   * Constructs a {@code BlinkEffect} with a 1.0-second pulse period that requires {@code leds}. Use
   * this for attention-grabbing driver feedback such as "game piece acquired" or "locked onto
   * target".
   *
   * @param leds the LED manager owning the strip
   * @param name the name of the strip slice to drive
   * @param color the color to pulse
   */
  public BlinkEffect(LedsManager leds, String name, Color8Bit color) {
    this(leds, name, color, 1.0, true);
  }

  /**
   * Constructs a {@code BlinkEffect} with a custom pulse period that requires {@code leds}. Use a
   * shorter period (such as {@code 0.25 s}) for urgent warnings like low battery or endgame.
   *
   * @param leds the LED manager owning the strip
   * @param name the name of the strip slice to drive
   * @param color the color to pulse
   * @param period the full blink cycle period, in seconds
   */
  public BlinkEffect(LedsManager leds, String name, Color8Bit color, double period) {
    this(leds, name, color, period, true);
  }

  /**
   * Constructs a {@code BlinkEffect} with full control over subsystem requirements. Pass {@code
   * addRequirement = false} when running independent LED effects on separate strip slices in
   * parallel without cancelling each other.
   *
   * @param leds the LED manager owning the strip
   * @param name the name of the strip slice to drive
   * @param color the color to pulse
   * @param period the full blink cycle period, in seconds
   * @param addRequirement {@code true} to require {@code leds} (cancelling other LED commands),
   *     {@code false} to run alongside commands on other slices
   */
  public BlinkEffect(
      LedsManager leds, String name, Color8Bit color, double period, boolean addRequirement) {
    this.ledStrip = leds.getLedStrip(name);
    this.color = color;
    this.period = period;

    if (addRequirement) {
      addRequirements(leds);
    }
  }

  /** Records the start timestamp so the cosine pulse always begins at full brightness. */
  @Override
  public void initialize() {
    startTime = Timer.getFPGATimestamp();
  }

  /**
   * Updates every LED in the slice along the cosine brightness curve for the current elapsed time.
   */
  @Override
  public void execute() {
    double elapsedTime = Timer.getFPGATimestamp() - startTime;
    double blinkMultiplier = Math.cos(elapsedTime * 2.0 * Math.PI * 1.0 / period) * 0.5 + 0.5;

    int red = (int) (color.red * blinkMultiplier);
    int green = (int) (color.green * blinkMultiplier);
    int blue = (int) (color.blue * blinkMultiplier);

    for (int i = 0; i < ledStrip.getLength(); i++) {
      ledStrip.setRGB(i, red, green, blue);
    }
  }

  /** Leaves the strip in its last written state when cancelled or replaced by another effect. */
  @Override
  public void end(boolean interrupted) {}

  /**
   * Always returns {@code false} so the blink runs until interrupted or ended by a decorator such
   * as {@code .withTimeout(...)} or {@code whileTrue(...)}.
   *
   * @return {@code false}
   */
  @Override
  public boolean isFinished() {
    return false;
  }
}
