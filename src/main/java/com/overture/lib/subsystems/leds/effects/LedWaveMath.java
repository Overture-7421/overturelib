// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.leds.effects;

/** Package-private waveform math helpers for animated LED effects. */
final class LedWaveMath {
  /** Utility class; not instantiable. */
  private LedWaveMath() {}

  /**
   * Computes a smooth cosine pulse multiplier in {@code [0, 1]} starting at {@code 1.0} at {@code
   * elapsedSeconds = 0}.
   *
   * @param elapsedSeconds elapsed animation time, in seconds
   * @param periodSeconds full blink period, in seconds
   * @return brightness multiplier in {@code [0, 1]}
   */
  static double cosinePulse(double elapsedSeconds, double periodSeconds) {
    return Math.cos(elapsedSeconds * 2.0 * Math.PI * 1.0 / periodSeconds) * 0.5 + 0.5;
  }
}
