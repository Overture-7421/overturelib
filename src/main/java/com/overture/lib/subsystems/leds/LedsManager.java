// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.leds;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.AddressableLEDBufferView;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.HashMap;
import java.util.Map;

/** Owns one addressable LED strip and hands out named views into it. */
public class LedsManager extends SubsystemBase {
  /** A named, contiguous slice of the physical strip. */
  public static class LedStripRange {
    /** Index of the first LED in the slice, inclusive. */
    public int startLed;

    /** Index of the last LED in the slice, inclusive. */
    public int endLed;

    /** Whether the slice runs backwards along the physical strip. */
    public boolean reversed = false;

    /**
     * Constructs a forward-ordered LED strip range from {@code startLed} to {@code endLed}. Use
     * this in the map passed to {@link LedsManager} to divide one physical strip into named zones
     * (such as {@code "left"}, {@code "right"}, or {@code "all"}).
     *
     * @param startLed index of the first LED, inclusive (0-based)
     * @param endLed index of the last LED, inclusive
     */
    public LedStripRange(int startLed, int endLed) {
      this.startLed = startLed;
      this.endLed = endLed;
    }

    /**
     * Constructs an LED strip range with optional index reversal. Set {@code reversed} to {@code
     * true} when a physical segment is wired backwards (for example, the descending side of a U-
     * shaped strip) so animations run in the same direction on both sides.
     *
     * @param startLed index of the first LED, inclusive (0-based)
     * @param endLed index of the last LED, inclusive
     * @param reversed {@code true} if LED index 0 of this slice should map to {@code endLed}
     */
    public LedStripRange(int startLed, int endLed, boolean reversed) {
      this(startLed, endLed);
      this.reversed = reversed;
    }
  }

  private final AddressableLED ledStrip;
  private final AddressableLEDBuffer ledBuffer;
  private final Map<String, AddressableLEDBufferView> ledStripViews = new HashMap<>();

  /**
   * Constructs an {@code LedsManager} owning one physical {@link AddressableLED} strip on {@code
   * pwmPort} and creates named writable views for each slice in {@code ledStripMap}. Construct once
   * in {@code RobotContainer} and pass into LED effect commands like {@link
   * com.overture.lib.subsystems.leds.effects.StaticEffect} and {@link
   * com.overture.lib.subsystems.leds.effects.BlinkEffect}.
   *
   * @param pwmPort the PWM port the strip is wired to
   * @param ledLength total number of LEDs on the physical strip
   * @param ledStripMap map of slice names to inclusive LED index ranges
   * @throws IllegalArgumentException if any slice is inverted or runs past {@code ledLength - 1}
   */
  public LedsManager(int pwmPort, int ledLength, Map<String, LedStripRange> ledStripMap) {
    for (Map.Entry<String, LedStripRange> entry : ledStripMap.entrySet()) {
      LedStripRange range = entry.getValue();
      if (range.startLed < 0 || range.endLed < range.startLed) {
        throw new IllegalArgumentException(
            "Led strip has an invalid start/end range ("
                + range.startLed
                + ".."
                + range.endLed
                + ")");
      }

      if (range.startLed >= ledLength || range.endLed >= ledLength) {
        throw new IllegalArgumentException(
            "Led strip has a start or end led that is greater than the total length!!!");
      }
    }

    ledBuffer = new AddressableLEDBuffer(ledLength);

    for (Map.Entry<String, LedStripRange> entry : ledStripMap.entrySet()) {
      LedStripRange range = entry.getValue();
      AddressableLEDBufferView view = ledBuffer.createView(range.startLed, range.endLed);
      ledStripViews.put(entry.getKey(), range.reversed ? view.reversed() : view);
    }

    ledStrip = new AddressableLED(pwmPort);
    ledStrip.setLength(ledLength);
    ledStrip.setData(ledBuffer);
    ledStrip.start();
  }

  /**
   * Returns the writable buffer view for a named slice of the strip. Use this when writing a custom
   * LED effect command (such as a progress bar or rainbow animation) on one zone of the robot.
   *
   * @param name the name the slice was registered under in {@code ledStripMap}
   * @return a writable {@link AddressableLEDBufferView} covering that slice
   * @throws IllegalArgumentException if no slice was registered under {@code name}
   */
  public AddressableLEDBufferView getLedStrip(String name) {
    AddressableLEDBufferView view = ledStripViews.get(name);
    if (view == null) {
      throw new IllegalArgumentException("No led strip registered under the name " + name);
    }
    return view;
  }

  /**
   * Pushes the current LED buffer out to the physical strip. Called automatically by the WPILib
   * command scheduler each robot loop.
   */
  @Override
  public void periodic() {
    ledStrip.setData(ledBuffer);
  }
}
