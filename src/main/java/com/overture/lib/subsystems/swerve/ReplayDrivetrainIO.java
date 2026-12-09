// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Package-private deterministic {@link DrivetrainIO} feeding recorded {@link InputFrame}s back into
 * {@link SwerveChassis} without physical or simulated CAN hardware.
 */
final class ReplayDrivetrainIO implements DrivetrainIO {
  private InputFrame currentFrame;

  /** Creates a replay I/O seeded with {@code initialFrame}. */
  ReplayDrivetrainIO(InputFrame initialFrame) {
    this.currentFrame = Objects.requireNonNull(initialFrame, "initialFrame");
  }

  /** Advances the active frame returned by the next {@link #readInputs(Inputs)} call. */
  void setCurrentFrame(InputFrame frame) {
    this.currentFrame = Objects.requireNonNull(frame, "frame");
  }

  @Override
  public void readInputs(Inputs out) {
    out.odometrySamples.clear();
    for (int i = 0; i < 4; i++) {
      Rotation2d angle = Rotation2d.fromRadians(currentFrame.moduleAnglesRad()[i]);
      out.modulePositions[i].distanceMeters = currentFrame.moduleDistancesM()[i];
      out.modulePositions[i].angle = angle;
      out.moduleStates[i].speedMetersPerSecond = currentFrame.moduleVelocitiesMps()[i];
      out.moduleStates[i].angle = angle;
      out.driveStatorCurrentsA[i] = currentFrame.driveStatorCurrentsA()[i];
      out.driveSupplyCurrentsA[i] = currentFrame.driveSupplyCurrentsA()[i];
      out.driveVoltagesV[i] = 0.0;
      out.driveClosedLoopFeedForward[i] = 0.0;
      out.usesTorqueCurrentControl[i] = true;
    }
    out.yaw = Rotation2d.fromRadians(currentFrame.yawRadians());
    out.gyroOmegaRadPerSec = currentFrame.gyroOmegaRadPerSec();
    out.pitchDegrees = currentFrame.pitchDegrees();
    out.rollDegrees = currentFrame.rollDegrees();
    out.linearAccelRobot = new Translation2d(currentFrame.accelXMps2(), currentFrame.accelYMps2());
    out.batteryVoltageV = currentFrame.batteryVoltageV();
  }

  @Override
  public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {}

  @Override
  public void setVoltageDriveStraight(double volts) {}

  @Override
  public void updateConnectionAlerts() {}

  /**
   * Replays {@code frames} deterministically through a fresh {@link SwerveChassis} instance,
   * invoking {@code perTickHook} (if non-null) after each periodic update, and returns the sequence
   * of estimated poses.
   *
   * @param config drivetrain configuration matching the recorded robot
   * @param frames chronological recorded input frames
   * @param perTickHook optional callback invoked each tick after {@code periodic()} (nullable)
   * @return list of replayed fused poses (one per input frame)
   */
  static List<Pose2d> runReplay(
      SwerveChassisConfig config, List<InputFrame> frames, Consumer<SwerveChassis> perTickHook) {
    Objects.requireNonNull(config, "config");
    Objects.requireNonNull(frames, "frames");
    if (frames.isEmpty()) {
      return List.of();
    }
    InputFrame first = frames.get(0);
    ReplayDrivetrainIO io = new ReplayDrivetrainIO(first);
    double[] clock = {first.timestampSeconds()};
    boolean[] enabled = {first.enabled()};
    List<Pose2d> poses = new ArrayList<>(frames.size());

    try (SwerveChassis chassis = new SwerveChassis(config, io, () -> clock[0], () -> enabled[0])) {
      for (int i = 0; i < frames.size(); i++) {
        InputFrame frame = frames.get(i);
        io.setCurrentFrame(frame);
        clock[0] = frame.timestampSeconds();
        enabled[0] = frame.enabled();
        chassis.periodic();
        List<VisionMeasurement> vis = frame.visionMeasurements();
        for (int v = 0; v < vis.size(); v++) {
          chassis.addVisionMeasurement(vis.get(v));
        }
        if (perTickHook != null) {
          perTickHook.accept(chassis);
        }
        chassis.flushOutputs();
        poses.add(chassis.getEstimatedPose());
      }
    }
    return poses;
  }
}
