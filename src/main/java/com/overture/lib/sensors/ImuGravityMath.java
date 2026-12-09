// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.sensors;

import edu.wpi.first.math.geometry.Translation3d;

/** Package-private pure 3D gravity-projection math helpers for {@link OverPigeon}. */
final class ImuGravityMath {
  /** Utility class; not instantiable. */
  private ImuGravityMath() {}

  /**
   * Subtracts 3D gravity projected via robot roll and pitch from chassis-frame proper acceleration,
   * returning {@code (NaN, NaN, NaN)} if proper-acceleration magnitude is below {@code 1 m/s^2}.
   *
   * @param axMps2 chassis-frame proper X acceleration, in m/s^2
   * @param ayMps2 chassis-frame proper Y acceleration, in m/s^2
   * @param azMps2 chassis-frame proper Z acceleration, in m/s^2
   * @param rollRad robot roll angle, in radians
   * @param pitchRad robot pitch angle, in radians
   * @param gravityMps2 standard gravitational acceleration, in m/s^2
   * @return gravity-compensated chassis-frame linear acceleration, in m/s^2
   */
  static Translation3d subtractChassisGravity(
      double axMps2,
      double ayMps2,
      double azMps2,
      double rollRad,
      double pitchRad,
      double gravityMps2) {
    double normSq = axMps2 * axMps2 + ayMps2 * ayMps2 + azMps2 * azMps2;
    if (!Double.isFinite(normSq) || normSq < 1.0) {
      return new Translation3d(Double.NaN, Double.NaN, Double.NaN);
    }
    double gx = -gravityMps2 * Math.sin(pitchRad);
    double gy = gravityMps2 * Math.cos(pitchRad) * Math.sin(rollRad);
    double gz = gravityMps2 * Math.cos(pitchRad) * Math.cos(rollRad);
    return new Translation3d(axMps2 - gx, ayMps2 - gy, azMps2 - gz);
  }
}
