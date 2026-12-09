// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.VisionMeasurement;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * Immutable per-loop sensor and vision snapshot captured by {@link InputRecorder} for offline
 * deterministic replay through {@link SwerveChassis#replay(SwerveChassisConfig, List)}.
 *
 * @param timestampSeconds loop timestamp, in seconds
 * @param enabled {@code true} when robot was enabled
 * @param yawRadians IMU yaw angle, in radians
 * @param gyroOmegaRadPerSec IMU yaw rate, in rad/s
 * @param pitchDegrees IMU pitch angle, in degrees
 * @param rollDegrees IMU roll angle, in degrees
 * @param accelXMps2 robot-frame +X linear acceleration, in m/s^2
 * @param accelYMps2 robot-frame +Y linear acceleration, in m/s^2
 * @param batteryVoltageV battery bus voltage, in volts
 * @param moduleDistancesM length-4 wheel distances (FL, FR, BL, BR), in meters
 * @param moduleAnglesRad length-4 wheel steer angles, in radians
 * @param moduleVelocitiesMps length-4 wheel linear speeds, in m/s
 * @param driveStatorCurrentsA length-4 drive stator currents, in amps
 * @param driveSupplyCurrentsA length-4 drive supply currents, in amps
 * @param recordedPose fused robot pose recorded on that tick
 * @param visionMeasurements vision measurements fed during that tick
 */
public record InputFrame(
    double timestampSeconds,
    boolean enabled,
    double yawRadians,
    double gyroOmegaRadPerSec,
    double pitchDegrees,
    double rollDegrees,
    double accelXMps2,
    double accelYMps2,
    double batteryVoltageV,
    double[] moduleDistancesM,
    double[] moduleAnglesRad,
    double[] moduleVelocitiesMps,
    double[] driveStatorCurrentsA,
    double[] driveSupplyCurrentsA,
    Pose2d recordedPose,
    List<VisionMeasurement> visionMeasurements) {

  private static final int kBaseFieldCount = 32;

  /**
   * Serializes this frame into a single pure-ASCII CSV line (with optional semicolon-delimited
   * vision entries in the final column) for saving match recordings to disk.
   *
   * @return single-line serialized representation
   */
  public String toLine() {
    StringBuilder sb = new StringBuilder(256);
    sb.append(timestampSeconds)
        .append(',')
        .append(enabled ? 1 : 0)
        .append(',')
        .append(yawRadians)
        .append(',')
        .append(gyroOmegaRadPerSec)
        .append(',')
        .append(pitchDegrees)
        .append(',')
        .append(rollDegrees)
        .append(',')
        .append(accelXMps2)
        .append(',')
        .append(accelYMps2)
        .append(',')
        .append(batteryVoltageV);
    appendArray(sb, moduleDistancesM);
    appendArray(sb, moduleAnglesRad);
    appendArray(sb, moduleVelocitiesMps);
    appendArray(sb, driveStatorCurrentsA);
    appendArray(sb, driveSupplyCurrentsA);
    sb.append(',')
        .append(recordedPose.getX())
        .append(',')
        .append(recordedPose.getY())
        .append(',')
        .append(recordedPose.getRotation().getRadians())
        .append(',');
    appendVision(sb, visionMeasurements);
    return sb.toString();
  }

  /**
   * Parses a single line produced by {@link #toLine()} back into an {@link InputFrame}.
   *
   * @param line single CSV record line
   * @return reconstructed {@code InputFrame}
   */
  public static InputFrame fromLine(String line) {
    String[] parts = line.split(",", kBaseFieldCount + 1);
    if (parts.length < kBaseFieldCount) {
      throw new IllegalArgumentException("Malformed InputFrame line: " + line);
    }
    int idx = 0;
    double ts = Double.parseDouble(parts[idx++]);
    boolean en = Integer.parseInt(parts[idx++]) != 0;
    double yaw = Double.parseDouble(parts[idx++]);
    double omega = Double.parseDouble(parts[idx++]);
    double pitch = Double.parseDouble(parts[idx++]);
    double roll = Double.parseDouble(parts[idx++]);
    double ax = Double.parseDouble(parts[idx++]);
    double ay = Double.parseDouble(parts[idx++]);
    double batt = Double.parseDouble(parts[idx++]);
    double[] dists = parseArray(parts, idx);
    idx += 4;
    double[] angles = parseArray(parts, idx);
    idx += 4;
    double[] vels = parseArray(parts, idx);
    idx += 4;
    double[] stators = parseArray(parts, idx);
    idx += 4;
    double[] supplies = parseArray(parts, idx);
    idx += 4;
    Pose2d pose =
        new Pose2d(
            Double.parseDouble(parts[idx++]),
            Double.parseDouble(parts[idx++]),
            Rotation2d.fromRadians(Double.parseDouble(parts[idx++])));
    List<VisionMeasurement> vis =
        parts.length > kBaseFieldCount ? parseVision(parts[kBaseFieldCount]) : List.of();
    return new InputFrame(
        ts, en, yaw, omega, pitch, roll, ax, ay, batt, dists, angles, vels, stators, supplies, pose,
        vis);
  }

  /** Appends 4 comma-prefixed doubles from {@code values} to {@code sb}. */
  private static void appendArray(StringBuilder sb, double[] values) {
    for (int i = 0; i < 4; i++) {
      sb.append(',').append(values[i]);
    }
  }

  /** Parses 4 doubles starting at {@code offset} in {@code parts}. */
  private static double[] parseArray(String[] parts, int offset) {
    double[] out = new double[4];
    for (int i = 0; i < 4; i++) {
      out[i] = Double.parseDouble(parts[offset + i]);
    }
    return out;
  }

  /** Serializes zero or more {@link VisionMeasurement} records separated by semicolons. */
  private static void appendVision(StringBuilder sb, List<VisionMeasurement> list) {
    for (int i = 0; i < list.size(); i++) {
      if (i > 0) {
        sb.append(';');
      }
      appendSingleVision(sb, list.get(i));
    }
  }

  /** Serializes one {@link VisionMeasurement} as pipe-delimited fields into {@code sb}. */
  private static void appendSingleVision(StringBuilder sb, VisionMeasurement m) {
    Transform2d tf = m.robotToCamera();
    Translation2d c = m.tagCentroidField();
    sb.append(m.pose().getX())
        .append('|')
        .append(m.pose().getY())
        .append('|')
        .append(m.pose().getRotation().getRadians())
        .append('|')
        .append(m.timestampSeconds())
        .append('|')
        .append(m.cameraId())
        .append('|')
        .append(tf != null ? tf.getX() : 0.0)
        .append('|')
        .append(tf != null ? tf.getY() : 0.0)
        .append('|')
        .append(tf != null ? tf.getRotation().getRadians() : 0.0)
        .append('|')
        .append(m.tagCount())
        .append('|')
        .append(m.avgTagDistanceMeters())
        .append('|')
        .append(m.ambiguity())
        .append('|')
        .append(c != null ? c.getX() : Double.NaN)
        .append('|')
        .append(c != null ? c.getY() : Double.NaN)
        .append('|')
        .append(m.headingTrusted() ? 1 : 0)
        .append('|')
        .append(m.yawLatencySeconds())
        .append('|')
        .append(m.trustScale());
  }

  /** Parses semicolon-delimited {@link VisionMeasurement} entries from {@code field}. */
  private static List<VisionMeasurement> parseVision(String field) {
    if (field == null || field.isEmpty()) {
      return List.of();
    }
    String[] entries = field.split(";");
    List<VisionMeasurement> out = new ArrayList<>(entries.length);
    for (String entry : entries) {
      String[] p = entry.split("\\|");
      if (p.length < 16) {
        continue;
      }
      double cx = Double.parseDouble(p[11]);
      double cy = Double.parseDouble(p[12]);
      Translation2d centroid =
          (Double.isFinite(cx) && Double.isFinite(cy)) ? new Translation2d(cx, cy) : null;
      out.add(
          new VisionMeasurement(
              new Pose2d(
                  Double.parseDouble(p[0]),
                  Double.parseDouble(p[1]),
                  Rotation2d.fromRadians(Double.parseDouble(p[2]))),
              Double.parseDouble(p[3]),
              Integer.parseInt(p[4]),
              new Transform2d(
                  Double.parseDouble(p[5]),
                  Double.parseDouble(p[6]),
                  Rotation2d.fromRadians(Double.parseDouble(p[7]))),
              Integer.parseInt(p[8]),
              Double.parseDouble(p[9]),
              Double.parseDouble(p[10]),
              centroid,
              Integer.parseInt(p[13]) != 0,
              Double.parseDouble(p[14]),
              Double.parseDouble(p[15])));
    }
    return out;
  }
}
