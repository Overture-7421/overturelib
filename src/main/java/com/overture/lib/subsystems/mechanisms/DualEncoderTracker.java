// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.util.Alert;

/**
 * Internal monitor owned by {@link TurretMechanism} whenever a Vernier / Chinese Remainder Theorem
 * (CRT) dual-CANcoder pair is configured.
 *
 * <p>Solves the turret's true multi-turn angle from both absolute encoders, tracks consecutive
 * disagreement or disconnect faults, raises a Driver Station alert if a gear slips or a sensor
 * unplugs, and publishes diagnostic logs under {@code /<Name>/DualEncoder/...}.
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
   * Creates a dual-encoder health monitor and registers a high-priority Driver Station alert under
   * {@code "Mechanisms"}.
   *
   * @param mechanismName owning turret name used to label alerts
   * @param config dual-encoder gear tooth counts and fault limits
   * @param io real or test-double dual-encoder reader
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
   * Reads both absolute encoders, solves the turret angle inside {@code [minAngleDeg,
   * maxAngleDeg]}, checks whether the encoder-2 <em>residual</em> (disagreement) stays within
   * tolerance, updates the Driver Station alert, and returns the solved reading.
   *
   * @param minAngleDeg reverse travel limit of the turret, in degrees
   * @param maxAngleDeg forward travel limit of the turret, in degrees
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

  /** Returns {@code true} if both encoders should be re-checked every 20 ms periodic tick. */
  boolean isContinuousVerificationEnabled() {
    return config.verifyContinuously();
  }

  /**
   * Returns {@code true} while both encoders are connected and consecutive disagreement faults stay
   * below {@code maxConsecutiveFaults}.
   */
  boolean isHealthy() {
    return consecutiveFaults < config.maxConsecutiveFaults()
        && inputs.encoder1Connected
        && inputs.encoder2Connected;
  }

  /** Returns the most recent solved dual-encoder reading, or empty if never polled yet. */
  Optional<DualEncoderMath.Solution> getLastSolution() {
    return Optional.ofNullable(lastSolution);
  }

  /** Returns a short human-readable description of the last fault (empty string when healthy). */
  String getLastFaultReason() {
    return lastFaultReason;
  }

  /** Publishes dual-encoder health, solved angle, encoder-2 residual, and raw encoder angles. */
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

  /**
   * Counts a faulty reading and turns on the Driver Station alert once faults happen {@code
   * maxConsecutiveFaults} times in a row.
   */
  private void recordFault(String reason) {
    consecutiveFaults++;
    lastFaultReason = reason;
    if (consecutiveFaults >= config.maxConsecutiveFaults()) {
      faultAlert.set(true);
    }
  }
}
