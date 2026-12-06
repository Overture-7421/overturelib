// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

/** Drive motor closed-loop control strategy (identical in teleop and autonomous). */
public enum DriveControlMode {
  /**
   * Uses {@code VelocityTorqueCurrentFOC} when drive FOC is enabled (direct wheel force / current
   * feedforward) and falls back to {@code VelocityVoltage} otherwise.
   */
  PREFER_TORQUE_CURRENT_FOC,
  /** Always uses {@code VelocityVoltage} (with optional FOC flag) plus acceleration feedforward. */
  VELOCITY_VOLTAGE,
  /** Always uses {@code VelocityTorqueCurrentFOC} (requires Phoenix Pro). */
  VELOCITY_TORQUE_CURRENT_FOC
}
