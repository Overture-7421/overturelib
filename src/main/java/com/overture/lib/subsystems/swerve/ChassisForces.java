// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Objects;

/**
 * Optional robot-relative wheel or chassis force feedforward supplied alongside desired velocities
 * via {@link SwerveChassis#setTargetSpeeds(edu.wpi.first.math.kinematics.ChassisSpeeds,
 * ChassisForces)}.
 *
 * <p>Supports both whole-chassis wrenches ({@code fx, fy, torque}) and PathPlanner/Choreo
 * per-module robot-relative forces (FL, FR, BL, BR). All forces are in Newtons (or N*m for yaw
 * torque) in the robot frame (+X forward, +Y left, CCW positive) and are automatically clamped by
 * live tire traction and battery supply-current budgets inside {@code DrivetrainDynamics}.
 */
public final class ChassisForces {
  /** Shared zero-force instance incurring zero allocation on the default velocity-only path. */
  public static final ChassisForces ZERO = new ChassisForces(0.0, 0.0, 0.0, null, null);

  private final double fxNewtons;
  private final double fyNewtons;
  private final double torqueNm;
  private final double[] moduleFxNewtons;
  private final double[] moduleFyNewtons;
  private final boolean zero;

  /** Internal constructor storing either whole-chassis wrench or 4-module force arrays. */
  private ChassisForces(
      double fxNewtons,
      double fyNewtons,
      double torqueNm,
      double[] moduleFxNewtons,
      double[] moduleFyNewtons) {
    this.fxNewtons = Double.isFinite(fxNewtons) ? fxNewtons : 0.0;
    this.fyNewtons = Double.isFinite(fyNewtons) ? fyNewtons : 0.0;
    this.torqueNm = Double.isFinite(torqueNm) ? torqueNm : 0.0;
    this.moduleFxNewtons = moduleFxNewtons;
    this.moduleFyNewtons = moduleFyNewtons;
    this.zero = computeIsZero();
  }

  /**
   * Creates feedforward forces from a robot-relative whole-chassis force and yaw torque. Use this
   * when commanding an analytical acceleration ({@code F = m * a}) or pushing force.
   *
   * @param fxNewtons forward force (+X robot frame), in Newtons
   * @param fyNewtons leftward force (+Y robot frame), in Newtons
   * @param torqueNm yaw torque (CCW positive), in N*m
   * @return chassis-wrench feedforward instance
   */
  public static ChassisForces fromRobotRelative(
      double fxNewtons, double fyNewtons, double torqueNm) {
    if (fxNewtons == 0.0 && fyNewtons == 0.0 && torqueNm == 0.0) {
      return ZERO;
    }
    return new ChassisForces(fxNewtons, fyNewtons, torqueNm, null, null);
  }

  /**
   * Creates feedforward forces from a field-relative force and yaw torque rotated into the robot
   * frame using {@code robotHeading}. Use this inside field-oriented trajectory or pose controllers
   * such as {@link DriveToPoseCommand}.
   *
   * @param fieldFxNewtons field-relative X force, in Newtons
   * @param fieldFyNewtons field-relative Y force, in Newtons
   * @param torqueNm yaw torque (CCW positive), in N*m
   * @param robotHeading current field-relative robot heading
   * @return robot-relative chassis-wrench feedforward instance
   */
  public static ChassisForces fromFieldRelative(
      double fieldFxNewtons, double fieldFyNewtons, double torqueNm, Rotation2d robotHeading) {
    Objects.requireNonNull(robotHeading, "robotHeading");
    if (fieldFxNewtons == 0.0 && fieldFyNewtons == 0.0 && torqueNm == 0.0) {
      return ZERO;
    }
    Translation2d robotForce =
        new Translation2d(fieldFxNewtons, fieldFyNewtons).rotateBy(robotHeading.unaryMinus());
    return new ChassisForces(robotForce.getX(), robotForce.getY(), torqueNm, null, null);
  }

  /**
   * Creates feedforward forces directly from 4 per-module robot-relative force components (FL, FR,
   * BL, BR), matching PathPlanner {@code DriveFeedforwards} and Choreo {@code SwerveSample}
   * module-force arrays.
   *
   * @param moduleFxNewtons length-4 array of robot-frame X wheel forces, in Newtons
   * @param moduleFyNewtons length-4 array of robot-frame Y wheel forces, in Newtons
   * @return per-module force feedforward instance
   */
  public static ChassisForces fromPerWheelRobotRelative(
      double[] moduleFxNewtons, double[] moduleFyNewtons) {
    Objects.requireNonNull(moduleFxNewtons, "moduleFxNewtons");
    Objects.requireNonNull(moduleFyNewtons, "moduleFyNewtons");
    if (moduleFxNewtons.length != 4 || moduleFyNewtons.length != 4) {
      throw new IllegalArgumentException("Per-wheel force arrays must have length 4");
    }
    double[] copyX = new double[4];
    double[] copyY = new double[4];
    for (int i = 0; i < 4; i++) {
      copyX[i] = Double.isFinite(moduleFxNewtons[i]) ? moduleFxNewtons[i] : 0.0;
      copyY[i] = Double.isFinite(moduleFyNewtons[i]) ? moduleFyNewtons[i] : 0.0;
    }
    return new ChassisForces(0.0, 0.0, 0.0, copyX, copyY);
  }

  /**
   * Returns {@code true} when all force and torque components are zero.
   *
   * @return {@code true} if no external force feedforward is present
   */
  public boolean isZero() {
    return zero;
  }

  /**
   * Returns {@code true} when per-module force arrays were provided rather than a whole-chassis
   * wrench.
   *
   * @return {@code true} for per-module force representation
   */
  public boolean hasPerWheelForces() {
    return moduleFxNewtons != null;
  }

  /**
   * Returns the robot-frame X force component in chassis-wrench mode, in Newtons.
   *
   * @return forward force in Newtons
   */
  public double fxNewtons() {
    return fxNewtons;
  }

  /**
   * Returns the robot-frame Y force component in chassis-wrench mode, in Newtons.
   *
   * @return leftward force in Newtons
   */
  public double fyNewtons() {
    return fyNewtons;
  }

  /**
   * Returns the yaw torque component in chassis-wrench mode, in N*m.
   *
   * @return yaw torque in N*m
   */
  public double torqueNm() {
    return torqueNm;
  }

  /**
   * Returns the per-module robot-frame X force for module {@code index} (0=FL, 1=FR, 2=BL, 3=BR),
   * or {@code 0.0} in chassis-wrench mode.
   *
   * @param index module index in {@code [0, 3]}
   * @return module X force in Newtons
   */
  public double moduleFxNewtons(int index) {
    return moduleFxNewtons != null ? moduleFxNewtons[index] : 0.0;
  }

  /**
   * Returns the per-module robot-frame Y force for module {@code index} (0=FL, 1=FR, 2=BL, 3=BR),
   * or {@code 0.0} in chassis-wrench mode.
   *
   * @param index module index in {@code [0, 3]}
   * @return module Y force in Newtons
   */
  public double moduleFyNewtons(int index) {
    return moduleFyNewtons != null ? moduleFyNewtons[index] : 0.0;
  }

  /** Evaluates whether every stored wrench or per-module force component is zero. */
  private boolean computeIsZero() {
    if (moduleFxNewtons != null) {
      for (int i = 0; i < 4; i++) {
        if (Math.abs(moduleFxNewtons[i]) > 1e-9 || Math.abs(moduleFyNewtons[i]) > 1e-9) {
          return false;
        }
      }
      return true;
    }
    return Math.abs(fxNewtons) <= 1e-9 && Math.abs(fyNewtons) <= 1e-9 && Math.abs(torqueNm) <= 1e-9;
  }
}
