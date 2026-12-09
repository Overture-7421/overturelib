// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.VisionMeasurement;
import edu.wpi.first.math.geometry.Pose2d;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;

/**
 * In-memory and file-backed recorder capturing per-loop drivetrain sensor inputs and vision
 * measurements for deterministic offline replay ({@link SwerveChassis#replay}).
 *
 * <p>Attach an instance via {@link SwerveChassis#setInputRecorder(InputRecorder)} during testing or
 * matches to capture reproducible traces of slip or vision edge cases, then save with {@link
 * #save(Path)} and reload with {@link #load(Path)} in JUnit.
 */
public final class InputRecorder {
  /** Default recording cap (~200 seconds at 50 Hz). */
  public static final int kDefaultMaxFrames = 10_000;

  private static final String kHeaderLine = "# OvertureLib InputFrame v1";

  private final int maxFrames;
  private final List<InputFrame> frames = new ArrayList<>();
  private final List<VisionMeasurement> pendingVision = new ArrayList<>(4);

  /** Creates a recorder with the default capacity ({@value #kDefaultMaxFrames} frames). */
  public InputRecorder() {
    this(kDefaultMaxFrames);
  }

  /**
   * Creates a recorder bounded to at most {@code maxFrames} recorded ticks (stopping once full so
   * RoboRIO memory stays bounded).
   *
   * @param maxFrames maximum number of ticks to retain (must be positive)
   */
  public InputRecorder(int maxFrames) {
    if (maxFrames <= 0) {
      throw new IllegalArgumentException("maxFrames must be > 0");
    }
    this.maxFrames = maxFrames;
  }

  /**
   * Buffers a {@link VisionMeasurement} observed during the current tick to attach to the next
   * recorded {@link InputFrame}. Called automatically by {@link SwerveChassis} when attached.
   *
   * @param measurement vision measurement supplied to the chassis
   */
  synchronized void recordVision(VisionMeasurement measurement) {
    if (measurement != null && frames.size() < maxFrames) {
      pendingVision.add(measurement);
    }
  }

  /**
   * Captures a defensive copy of one periodic loop's sensor inputs and fused pose. Called
   * automatically by {@link SwerveChassis} when attached.
   *
   * @param timestampSeconds loop timestamp, in seconds
   * @param enabled robot enabled flag
   * @param ioInputs sensor snapshot populated during {@code periodic()}
   * @param fusedPose pose produced by {@code SlipAwarePoseEstimator}
   */
  synchronized void recordTick(
      double timestampSeconds, boolean enabled, DrivetrainIO.Inputs ioInputs, Pose2d fusedPose) {
    if (frames.size() >= maxFrames) {
      pendingVision.clear();
      return;
    }
    double[] dists = new double[4];
    double[] angles = new double[4];
    double[] vels = new double[4];
    double[] stators = new double[4];
    double[] supplies = new double[4];
    for (int i = 0; i < 4; i++) {
      dists[i] = ioInputs.modulePositions[i].distanceMeters;
      angles[i] = ioInputs.modulePositions[i].angle.getRadians();
      vels[i] = ioInputs.moduleStates[i].speedMetersPerSecond;
      stators[i] = ioInputs.driveStatorCurrentsA[i];
      supplies[i] = ioInputs.driveSupplyCurrentsA[i];
    }
    List<VisionMeasurement> visCopy =
        pendingVision.isEmpty() ? List.of() : List.copyOf(pendingVision);
    pendingVision.clear();
    frames.add(
        new InputFrame(
            timestampSeconds,
            enabled,
            ioInputs.yaw.getRadians(),
            ioInputs.gyroOmegaRadPerSec,
            ioInputs.pitchDegrees,
            ioInputs.rollDegrees,
            ioInputs.linearAccelRobot.getX(),
            ioInputs.linearAccelRobot.getY(),
            ioInputs.batteryVoltageV,
            dists,
            angles,
            vels,
            stators,
            supplies,
            fusedPose,
            visCopy));
  }

  /**
   * Returns an unmodifiable snapshot of all recorded {@link InputFrame}s in chronological order.
   *
   * @return recorded frames
   */
  public synchronized List<InputFrame> getFrames() {
    return Collections.unmodifiableList(new ArrayList<>(frames));
  }

  /**
   * Returns the number of recorded frames currently stored.
   *
   * @return frame count
   */
  public synchronized int size() {
    return frames.size();
  }

  /** Clears all recorded frames and buffered vision measurements. */
  public synchronized void clear() {
    frames.clear();
    pendingVision.clear();
  }

  /**
   * Writes all recorded frames to {@code outputPath} in portable ASCII format. Use this on disable
   * or in simulation to archive a recording for offline JUnit replay.
   *
   * @param outputPath destination file path
   * @throws IOException if writing fails
   */
  public synchronized void save(Path outputPath) throws IOException {
    Objects.requireNonNull(outputPath, "outputPath");
    try (BufferedWriter writer = Files.newBufferedWriter(outputPath, StandardCharsets.UTF_8)) {
      writer.write(kHeaderLine);
      writer.newLine();
      for (int i = 0; i < frames.size(); i++) {
        writer.write(frames.get(i).toLine());
        writer.newLine();
      }
    }
  }

  /**
   * Loads a list of {@link InputFrame}s previously written by {@link #save(Path)}. Use this in
   * offline JUnit tests to replay real match or simulation traces.
   *
   * @param inputPath source recording file path
   * @return loaded frames in chronological order
   * @throws IOException if reading fails
   */
  public static List<InputFrame> load(Path inputPath) throws IOException {
    Objects.requireNonNull(inputPath, "inputPath");
    return parseLines(Files.readAllLines(inputPath, StandardCharsets.UTF_8));
  }

  /**
   * Parses recorded {@link InputFrame} lines (ignoring blank lines and {@code #} header comments).
   * Use this when loading a recording from a classpath test resource stream.
   *
   * @param lines raw text lines from a recording file
   * @return parsed frames in chronological order
   */
  public static List<InputFrame> parseLines(List<String> lines) {
    Objects.requireNonNull(lines, "lines");
    List<InputFrame> loaded = new ArrayList<>(lines.size());
    for (int i = 0; i < lines.size(); i++) {
      String line = lines.get(i).trim();
      if (line.isEmpty() || line.startsWith("#")) {
        continue;
      }
      loaded.add(InputFrame.fromLine(line));
    }
    return loaded;
  }
}
