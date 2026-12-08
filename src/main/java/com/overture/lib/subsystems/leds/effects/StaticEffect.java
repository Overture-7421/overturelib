// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.leds.effects;

import com.overture.lib.subsystems.leds.LedsManager;
import edu.wpi.first.wpilibj.AddressableLEDBufferView;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;

/** Holds a strip at a single solid color. */
public class StaticEffect extends Command {
  private final AddressableLEDBufferView ledStrip;
  private final Color8Bit color;

  /**
   * Constructs a {@code StaticEffect} that requires {@code leds}. Use this as the LED subsystem's
   * default idle color or as a steady state indicator (for example, solid green when ready to
   * shoot).
   *
   * @param leds the LED manager owning the strip
   * @param name the name of the strip slice to drive
   * @param color the solid color to display
   */
  public StaticEffect(LedsManager leds, String name, Color8Bit color) {
    this(leds, name, color, true);
  }

  /**
   * Constructs a {@code StaticEffect} with optional subsystem requirement. Pass {@code
   * addRequirement = false} when lighting independent slices simultaneously in parallel commands.
   *
   * @param leds the LED manager owning the strip
   * @param name the name of the strip slice to drive
   * @param color the solid color to display
   * @param addRequirement {@code true} to require {@code leds}, {@code false} to avoid interrupting
   *     commands on other slices
   */
  public StaticEffect(LedsManager leds, String name, Color8Bit color, boolean addRequirement) {
    this.ledStrip = leds.getLedStrip(name);
    this.color = color;
    if (addRequirement) {
      addRequirements(leds);
    }
  }

  /** Fills every LED in the target slice with the configured solid RGB color. */
  @Override
  public void initialize() {
    for (int i = 0; i < ledStrip.getLength(); i++) {
      ledStrip.setRGB(i, color.red, color.green, color.blue);
    }
  }

  /** No-op because the solid color is written once in {@link #initialize()}. */
  @Override
  public void execute() {}

  /** Leaves the strip unchanged when interrupted or replaced by another effect. */
  @Override
  public void end(boolean interrupted) {}

  /**
   * Always returns {@code false} so the solid color remains active until replaced or interrupted.
   *
   * @return {@code false}
   */
  @Override
  public boolean isFinished() {
    return false;
  }
}
