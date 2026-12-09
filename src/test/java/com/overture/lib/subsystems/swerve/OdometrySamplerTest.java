// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class OdometrySamplerTest {
  private static SwerveModulePosition[] uniformPositions(double distMeters) {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero),
      new SwerveModulePosition(distMeters, Rotation2d.kZero)
    };
  }

  @Test
  void sampleTimeMathCompensatesLatencyClampsAndDeduplicates() {
    assertEquals(9.995, SampleTimeMath.latencyCompensatedTimestamp(10.0, 0.005), 1e-9);
    assertEquals(9.900, SampleTimeMath.latencyCompensatedTimestamp(10.0, 0.5), 1e-9);
    assertEquals(10.0, SampleTimeMath.latencyCompensatedTimestamp(10.0, Double.NaN), 1e-9);
    assertEquals(10.0, SampleTimeMath.latencyCompensatedTimestamp(10.0, -0.02), 1e-9);
    assertEquals(0.015, SampleTimeMath.averageLatencySeconds(0.01, 0.02, Double.NaN), 1e-9);

    assertFalse(SampleTimeMath.isDuplicateOrStale(1.0, Double.NaN));
    assertTrue(SampleTimeMath.isDuplicateOrStale(1.00005, 1.0));
    assertTrue(SampleTimeMath.isDuplicateOrStale(0.99, 1.0));
    assertFalse(SampleTimeMath.isDuplicateOrStale(1.004, 1.0));
  }

  @Test
  void queuePreservesFifoOrderAndDropsOldestOnOverflow() {
    OdometryQueue q = new OdometryQueue(3);
    for (int i = 1; i <= 5; i++) {
      q.offer(
          new OdometrySample(
              i * 0.004, Rotation2d.kZero, uniformPositions(i * 0.01), 0.0, 0.0, 0.0, 0.0));
    }
    assertEquals(3, q.size());
    assertEquals(2L, q.droppedCount());

    List<OdometrySample> drained = new ArrayList<>();
    assertEquals(3, q.drainInto(drained));
    assertEquals(0, q.size());
    assertEquals(0.012, drained.get(0).timestampSeconds(), 1e-9);
    assertEquals(0.016, drained.get(1).timestampSeconds(), 1e-9);
    assertEquals(0.020, drained.get(2).timestampSeconds(), 1e-9);
  }

  @Test
  void pollOnceDrivesRefreshCaptureAndQueueDeterministically() {
    OdometryQueue queue = new OdometryQueue();
    int[] refreshCount = {0};
    double[] t = {1.0};
    try (OdometrySampler sampler =
        new OdometrySampler(
            () -> {},
            () -> refreshCount[0]++,
            () -> {
              t[0] += 0.004;
              return new OdometrySample(
                  t[0],
                  Rotation2d.kZero,
                  uniformPositions(refreshCount[0] * 0.01),
                  0.0,
                  0.0,
                  0.0,
                  0.0);
            },
            queue,
            250.0)) {
      sampler.pollOnce();
      sampler.pollOnce();
      sampler.pollOnce();
    }
    assertEquals(3, refreshCount[0]);
    List<OdometrySample> out = new ArrayList<>();
    assertEquals(3, queue.drainInto(out));
    assertEquals(1.004, out.get(0).timestampSeconds(), 1e-9);
    assertEquals(1.012, out.get(2).timestampSeconds(), 1e-9);
  }

  @Test
  void multiSampleSubStepsMatchStraightLineIntegrationExactly() {
    SwerveDriveKinematics kin =
        new SwerveDriveKinematics(
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3));
    SlipAwarePoseEstimator single =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, uniformPositions(0.0), new Pose2d());
    SlipAwarePoseEstimator multi =
        new SlipAwarePoseEstimator(kin, Rotation2d.kZero, uniformPositions(0.0), new Pose2d());

    single.updateWithTime(0.020, Rotation2d.kZero, uniformPositions(0.10), Double.NaN, Double.NaN);
    for (int i = 1; i <= 5; i++) {
      multi.updateWithTime(
          i * 0.004, Rotation2d.kZero, uniformPositions(i * 0.02), Double.NaN, Double.NaN);
    }

    assertEquals(single.getEstimatedPosition().getX(), multi.getEstimatedPosition().getX(), 1e-9);
    assertEquals(single.getEstimatedPosition().getY(), multi.getEstimatedPosition().getY(), 1e-9);
  }
}
