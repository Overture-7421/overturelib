// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

/** Package-private pure joystick axis-shaping math helpers for {@link Utils}. */
final class AxisMath {
  /** Utility class; not instantiable. */
  private AxisMath() {}

  /**
   * Applies deadzone scaling and a cubic-linear blend to a signed joystick axis value.
   *
   * @param axisValue raw joystick axis value in {@code [-1, 1]}
   * @param deadzone magnitude floor in {@code [0, 1)} below which zero is returned
   * @param exponentialGain cubic weight in {@code [0, 1]}
   * @return shaped axis value in {@code [-1, 1]}
   */
  static double cubicLinearBlend(double axisValue, double deadzone, double exponentialGain) {
    double axisMag = Math.abs(axisValue);
    if (axisMag < deadzone) {
      return 0.0;
    }
    double normalized = (axisMag - deadzone) / (1.0 - deadzone);
    double res = exponentialGain * Math.pow(normalized, 3) + (1.0 - exponentialGain) * normalized;
    return res * Math.signum(axisValue);
  }
}
