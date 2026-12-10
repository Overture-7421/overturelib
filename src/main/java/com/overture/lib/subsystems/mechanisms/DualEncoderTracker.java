// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.util.Alert;

/**
 * Package-private Vernier / CRT dual-encoder health monitor and solver coordinator owned by {@link
 * TurretMechanism} when {@link DualEncoderConfig} is configured.
 */
final class DualEncoderTracker implements AutoCloseable {
  private final DualEncoderConfig config;
  private final DualEncoderIO io;
  private final DualEncoderIO.Inputs inputs = new DualEncoderIO.Inputs();
  private final Alert faultAlert;

  private DualEncoderMath.Solution lastSolution;
  private int consecutiveFaults = 0;
  private String lastFaultReason = "";

  /**
   * Constructs a tracker owning {@code io} and a Driver Station alert under {@code "Mechanisms"}.
   *
   * @param mechanismName owning turret name for alert labels
   * @param config dual-encoder tooth counts and fault thresholds
   * @param io dual-encoder hardware or fake IO seam
   */
  DualEncoderTracker(String mechanismName, DualEncoderConfig config, DualEncoderIO io) {
    this.config = Objects.requireNonNull(config, "config");
    this.io = Objects.requireNonNull(io, "io");
    this.faultAlert =
        new Alert(
            "Mechanisms",
            mechanismName + "-DualEncoder",
            mechanismName + " dual-encoder turret reading fault (check gear mesh / offsets)",
            Alert.Level.HIGH);
  }

  /**
   * Refreshes both absolute encoders, solves the turret angle within {@code [minDeg, maxDeg]},
   * updates fault counters and Driver Station alert, and returns the solved reading.
   *
   * @param minAngleDeg minimum reachable turret angle in degrees
   * @param maxAngleDeg maximum reachable turret angle in degrees
   * @return latest {@link DualEncoderMath.Solution}
   */
  DualEncoderMath.Solution poll(double minAngleDeg, double maxAngleDeg) {
    io.updateInputs(inputs);
    if (!inputs.encoder1Connected || !inputs.encoder2Connected) {
      recordFault("encoder disconnected");
      lastSolution =
          new DualEncoderMath.Solution(
              Double.NaN,
              Double.NaN,
              Double.POSITIVE_INFINITY,
              inputs.encoder1Degrees,
              inputs.encoder2Degrees,
              false);
      return lastSolution;
    }
    DualEncoderMath.Solution sol =
        DualEncoderMath.solveTurretAngleDegrees(
            inputs.encoder1Degrees,
            inputs.encoder2Degrees,
            config.turretGearTeeth(),
            config.encoder1GearTeeth(),
            config.encoder2GearTeeth(),
            minAngleDeg,
            maxAngleDeg,
            config.maxResidualDegrees());
    lastSolution = sol;
    if (sol.valid()) {
      consecutiveFaults = 0;
      lastFaultReason = "";
      faultAlert.set(false);
    } else {
      recordFault("residual " + String.format("%.1f deg", sol.residualDegrees()));
    }
    return sol;
  }

  /** Returns whether continuous periodic verification is enabled in {@link DualEncoderConfig}. */
  boolean isContinuousVerificationEnabled() {
    return config.verifyContinuously();
  }

  /** Returns {@code true} when consecutive faults remain below {@code maxConsecutiveFaults}. */
  boolean isHealthy() {
    return consecutiveFaults < config.maxConsecutiveFaults()
        && inputs.encoder1Connected
        && inputs.encoder2Connected;
  }

  /** Returns the latest dual-encoder solution, if polled at least once. */
  Optional<DualEncoderMath.Solution> getLastSolution() {
    return Optional.ofNullable(lastSolution);
  }

  /** Returns the most recent fault description (empty string when healthy). */
  String getLastFaultReason() {
    return lastFaultReason;
  }

  /** Logs encoder angles, solved CRT angle, encoder-2 residual, and health state. */
  void logTelemetry(String prefix) {
    String base = prefix + "/DualEncoder";
    Logging.logBoolean(base + "/Healthy", isHealthy(), Logging.Destination.BOTH);
    if (lastSolution != null) {
      Logging.logDouble(
          base + "/AngleDeg", lastSolution.angleDegrees(), "deg", Logging.Destination.LOG_ONLY);
      Logging.logDouble(
          base + "/ResidualDeg", lastSolution.residualDegrees(), "deg", Logging.Destination.BOTH);
      Logging.logDouble(
          base + "/Encoder1Deg",
          lastSolution.encoder1Degrees(),
          "deg",
          Logging.Destination.LOG_ONLY);
      Logging.logDouble(
          base + "/Encoder2Deg",
          lastSolution.encoder2Degrees(),
          "deg",
          Logging.Destination.LOG_ONLY);
    }
  }

  @Override
  public void close() {
    faultAlert.close();
    io.close();
  }

  /** Increments fault count and latches the Driver Station alert once the threshold is reached. */
  private void recordFault(String reason) {
    consecutiveFaults++;
    lastFaultReason = reason;
    if (consecutiveFaults >= config.maxConsecutiveFaults()) {
      faultAlert.set(true);
    }
  }
}
