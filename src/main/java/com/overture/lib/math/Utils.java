// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

/** Small math helpers shared across the library. */
public final class Utils {
  private Utils() {}

  /**
   * Returns the sign of {@code value} as an integer ({@code 1}, {@code -1}, or {@code 0}). Use this
   * when deciding direction signs for static friction feedforward or symmetric joystick math.
   *
   * @param value the value to take the sign of
   * @return {@code 1} if positive, {@code -1} if negative, {@code 0} if zero
   */
  public static int sgn(double value) {
    return (int) (Math.signum(value));
  }

  /**
   * Applies a deadzone and cubic-linear blend to a raw joystick axis so small stick drift outputs
   * zero while small deliberate movements feel fine-grained and full deflection still reaches 1.0.
   * Use this in teleop drive commands with custom driver preferences for deadzone and sensitivity
   * curve (see {@code https://www.desmos.com/calculator/kvubon8yfw?lang=es}).
   *
   * @param axisValue the raw axis value from the joystick in {@code [-1, 1]}
   * @param deadzone magnitude threshold in {@code [0, 1)} below which {@code 0.0} is returned
   * @param exponentialGain cubic weight in {@code [0, 1]} ({@code 0} = purely linear, {@code 1} =
   *     purely cubic)
   * @return the shaped axis value in {@code [-1, 1]}
   */
  public static double applyAxisFilter(double axisValue, double deadzone, double exponentialGain) {
    double axisMag = Math.abs(axisValue);
    if (axisMag < deadzone) {
      return 0.0;
    }

    double res =
        exponentialGain * Math.pow((axisMag - deadzone) / (1 - deadzone), 3)
            + (1 - exponentialGain) * (axisMag - deadzone) / (1 - deadzone);

    return res * sgn(axisValue);
  }

  /**
   * Applies the axis filter with a custom deadzone and the default exponential gain of {@code 0.5}.
   * Use this for worn controllers that need a slightly larger deadzone while keeping the standard
   * response curve.
   *
   * @param axisValue the raw axis value from the joystick in {@code [-1, 1]}
   * @param deadzone magnitude threshold below which {@code 0.0} is returned
   * @return the shaped axis value in {@code [-1, 1]}
   */
  public static double applyAxisFilter(double axisValue, double deadzone) {
    return applyAxisFilter(axisValue, deadzone, 0.5);
  }

  /**
   * Applies the axis filter with the default deadzone of {@code 0.05} and exponential gain of
   * {@code 0.5}. Use this as the standard shaping function for teleop translation and rotation
   * joystick axes.
   *
   * @param axisValue the raw axis value from the joystick in {@code [-1, 1]}
   * @return the shaped axis value in {@code [-1, 1]}
   */
  public static double applyAxisFilter(double axisValue) {
    return applyAxisFilter(axisValue, 0.05, 0.5);
  }
}
