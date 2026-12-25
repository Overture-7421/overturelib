// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.gamepads;

/** Package-private pure 2D stick geometry helpers for {@link OverXboxController}. */
final class GamepadMath {
  /** Utility class; not instantiable. */
  private GamepadMath() {}

  /**
   * Computes radial stick deflection magnitude {@code sqrt(x^2 + y^2)}.
   *
   * @param x forward stick axis component
   * @param y leftward stick axis component
   * @return radial deflection magnitude
   */
  static double radialMagnitude(double x, double y) {
    return Math.hypot(x, y);
  }
}
