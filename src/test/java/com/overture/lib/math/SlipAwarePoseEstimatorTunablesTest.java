// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.tunable.Tunables;

class SlipAwarePoseEstimatorTunablesTest {
  private static final String kRoot = "/Swerve/Chassis/PoseEstimator";

  private static final SwerveDriveKinematics kKinematics =
      new SwerveDriveKinematics(
          new Translation2d(0.28, 0.28),
          new Translation2d(0.28, -0.28),
          new Translation2d(-0.28, 0.28),
          new Translation2d(-0.28, -0.28));

  private MockTunableBackend backend;

  @BeforeEach
  void setUp() {
    TunableRegistry.reset();
    backend = new MockTunableBackend();
    TunableRegistry.registerBackend("", backend);
  }

  @AfterEach
  void tearDown() {
    TunableRegistry.reset();
  }

  private static SwerveModulePosition[] zeroPositions() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }

  @Test
  void publishesCoreAdvancedAndReadOnlyStateEntriesAtExpectedPaths() {
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, zeroPositions(), Pose2d.ZERO);
    assertTrue(Tunables.publish(kRoot, est));
    TunableRegistry.update();

    // 12 core entries at top level
    String[] coreDoubles = {
      "/Odometry/PositionNoise",
      "/Odometry/DistanceNoise",
      "/Slip/ReactionThreshold",
      "/Slip/AlongSlipGain",
      "/Vision/TrustScale",
      "/Vision/MaxSingleTagDistance",
      "/Gates/MaxMahalanobisSq",
      "/Gates/PositionGateMin"
    };
    for (String suffix : coreDoubles) {
      assertNotNull(backend.getTunable(kRoot + suffix), "Missing core tunable: " + suffix);
    }
    assertFalse(backend.getBoolean(kRoot + "/ImuBlend/Enabled"));
    assertTrue(backend.getBoolean(kRoot + "/CameraOffsets/Learn"));
    assertTrue(backend.getBoolean(kRoot + "/CameraOffsets/Apply"));
    assertNotNull(backend.getTunable(kRoot + "/CameraOffsets/Reset"));

    // Spot-check Advanced entries across all 6 groups (including newly exposed slip thresholds)
    assertEquals(0.0004, backend.getDouble(kRoot + "/Advanced/Odometry/HeadingNoise"), 1e-12);
    assertEquals(0.45, backend.getDouble(kRoot + "/Advanced/Slip/KinematicThreshold"), 1e-12);
    assertEquals(0.75, backend.getDouble(kRoot + "/Advanced/Slip/GyroOmegaThreshold"), 1e-12);
    assertEquals(0.72, backend.getDouble(kRoot + "/Advanced/Slip/FilterSmoothing"), 1e-12);
    assertEquals(3.0, backend.getDouble(kRoot + "/Advanced/ImuBlend/Threshold"), 1e-12);
    assertEquals(0.025, backend.getDouble(kRoot + "/Advanced/Vision/RangeNoiseBase"), 1e-12);
    assertEquals(3.24, backend.getDouble(kRoot + "/Advanced/Gates/SoftMahalanobisSq"), 1e-12);
    assertEquals(3, backend.getInteger(kRoot + "/Advanced/Gates/RecoveryRejects"));
    assertEquals(0.25, backend.getDouble(kRoot + "/Advanced/CameraOffsets/LearningGain"), 1e-12);

    // 4 read-only State entries
    assertFalse(backend.getTunable(kRoot + "/State/SlipMagnitude").getConfig().isMutable());
    assertFalse(backend.getTunable(kRoot + "/State/Slipping").getConfig().isMutable());
    assertFalse(backend.getTunable(kRoot + "/State/PositionStdDev").getConfig().isMutable());
    assertFalse(backend.getTunable(kRoot + "/State/HeadingStdDev").getConfig().isMutable());
  }

  @Test
  void dashboardEditsUpdateConfigClampOutOfBoundsIgnoreNanAndTriggerResetAction() {
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(kKinematics, Rotation2d.ZERO, zeroPositions(), Pose2d.ZERO);
    Tunables.publish(kRoot, est);
    TunableRegistry.update();

    // Valid edit reaches config
    backend.setDouble(kRoot + "/Slip/ReactionThreshold", 4.5);
    backend.setBoolean(kRoot + "/ImuBlend/Enabled", true);
    backend.setDouble(kRoot + "/Vision/TrustScale", 2.5);
    TunableRegistry.update();

    SlipAwarePoseEstimator.Config snap = est.getConfigSnapshot();
    assertEquals(4.5, snap.get(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2), 1e-12);
    assertTrue(snap.get(PoseEstimatorParam.BoolParam.IMU_VELOCITY_BLEND_ENABLED));
    assertEquals(2.5, snap.get(PoseEstimatorParam.DoubleParam.VISION_TRUST_SCALE), 1e-12);

    // Out-of-bounds values clamp cleanly (including unified 15.0 max on Slip/ReactionThreshold and
    // cross-field TiltMaxDeg >= TiltStartDeg + 1.0 invariant)
    backend.setDouble(kRoot + "/Slip/ReactionThreshold", 999.0);
    backend.setDouble(kRoot + "/Vision/TrustScale", -5.0);
    backend.setInt(kRoot + "/Advanced/Gates/RecoveryRejects", 0);
    backend.setDouble(kRoot + "/Advanced/Odometry/TiltStartDeg", 18.0);
    backend.setDouble(kRoot + "/Advanced/Odometry/TiltMaxDeg", 10.0);
    TunableRegistry.update();

    snap = est.getConfigSnapshot();
    assertEquals(
        15.0, snap.get(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2), 1e-12);
    assertEquals(0.1, snap.get(PoseEstimatorParam.DoubleParam.VISION_TRUST_SCALE), 1e-12);
    assertEquals(1, snap.get(PoseEstimatorParam.IntParam.RECOVERY_CONSECUTIVE_REJECTS));
    assertEquals(18.0, snap.get(PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_START_DEG), 1e-12);
    assertEquals(19.0, snap.get(PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_MAX_DEG), 1e-12);

    // NaN / Infinity are ignored without corrupting the current value
    backend.setDouble(kRoot + "/Vision/TrustScale", Double.NaN);
    backend.setDouble(kRoot + "/Slip/ReactionThreshold", Double.POSITIVE_INFINITY);
    TunableRegistry.update();

    snap = est.getConfigSnapshot();
    assertEquals(0.1, snap.get(PoseEstimatorParam.DoubleParam.VISION_TRUST_SCALE), 1e-12);
    assertEquals(
        15.0, snap.get(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2), 1e-12);

    // Restore nominal vision trust before testing camera offset learning, freeze, and reset.
    backend.setDouble(kRoot + "/Vision/TrustScale", 1.0);
    TunableRegistry.update();

    // Learn an offset on camera 0, then freeze learning, then trigger CameraOffsets/Reset
    est.updateWithTime(0.02, Rotation2d.ZERO, zeroPositions(), 0.0, 0.0);
    est.addVisionMeasurement(
        new VisionMeasurement(
            new Pose2d(0.05, 0.0, Rotation2d.ZERO),
            0.02,
            0,
            Transform2d.ZERO,
            3,
            1.5,
            0.01,
            new Translation2d(2.0, 0.0),
            true,
            0.0,
            1.0));
    double learnedBeforeFreeze = est.getLearnedCameraOffset(0).xMeters();
    assertTrue(learnedBeforeFreeze > 0.001);

    backend.setBoolean(kRoot + "/CameraOffsets/Learn", false);
    TunableRegistry.update();
    est.updateWithTime(0.04, Rotation2d.ZERO, zeroPositions(), 0.0, 0.0);
    est.addVisionMeasurement(
        new VisionMeasurement(
            new Pose2d(0.08, 0.0, Rotation2d.ZERO),
            0.04,
            0,
            Transform2d.ZERO,
            3,
            1.5,
            0.01,
            new Translation2d(2.0, 0.0),
            true,
            0.0,
            1.0));
    assertEquals(learnedBeforeFreeze, est.getLearnedCameraOffset(0).xMeters(), 1e-12);

    // Reset button zeros all learned camera offsets
    backend.setBoolean(kRoot + "/CameraOffsets/Reset", true);
    TunableRegistry.update();
    assertEquals(0.0, est.getLearnedCameraOffset(0).xMeters(), 1e-12);
  }

  @Test
  void concurrentLiveTiltEditsNeverExposeInvertedStartAndMaxBounds() throws InterruptedException {
    SlipAwarePoseEstimator.Config cfg = SlipAwarePoseEstimator.Config.defaults();
    java.util.concurrent.atomic.AtomicBoolean running =
        new java.util.concurrent.atomic.AtomicBoolean(true);
    java.util.concurrent.atomic.AtomicBoolean sawViolation =
        new java.util.concurrent.atomic.AtomicBoolean(false);

    Thread reader =
        new Thread(() -> {
          while (running.get()) {
            SlipAwarePoseEstimator.Config snap = new SlipAwarePoseEstimator.Config(cfg);
            double start = snap.get(PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_START_DEG);
            double max = snap.get(PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_MAX_DEG);
            if (max < start + 1.0 - 1e-9) {
              sawViolation.set(true);
              break;
            }
          }
        });
    reader.start();
    try {
      for (int i = 0; i < 10_000 && !sawViolation.get(); i++) {
        cfg.setLive(
            PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_START_DEG, (i % 2 == 0) ? 20.0 : 4.0);
        cfg.setLive(
            PoseEstimatorParam.DoubleParam.TILT_DEWEIGHT_MAX_DEG, (i % 2 == 0) ? 5.0 : 25.0);
      }
    } finally {
      running.set(false);
      reader.join(5000);
    }
    assertFalse(sawViolation.get());
  }

  @Test
  void allPoseEstimatorParamDescriptorsHaveValidBoundsDefaultsAndTunablePaths() {
    SlipAwarePoseEstimator.Config defaults = SlipAwarePoseEstimator.Config.defaults();
    SlipAwarePoseEstimator est =
        new SlipAwarePoseEstimator(
            kKinematics, Rotation2d.ZERO, zeroPositions(), Pose2d.ZERO, defaults);
    Tunables.publish(kRoot, est);
    TunableRegistry.update();

    for (PoseEstimatorParam.DoubleParam p : PoseEstimatorParam.DoubleParam.values()) {
      assertTrue(p.defaultValue() >= p.min() && p.defaultValue() <= p.max(), "Bounds: " + p);
      assertEquals(p.defaultValue(), defaults.get(p), 1e-12, "Default mismatch: " + p);
      assertEquals(p.min(), p.clamp(p.min() - 100.0), 1e-12);
      assertEquals(p.max(), p.clamp(p.max() + 100.0), 1e-12);
      assertEquals(p.defaultValue(), p.clamp(Double.NaN), 1e-12);
      if (p.ntKey() != null) {
        String path = kRoot + (p.isAdvanced() ? "/Advanced/" : "/") + p.ntKey();
        assertNotNull(backend.getTunable(path), "Missing tunable for " + p);
      }
    }
    for (PoseEstimatorParam.IntParam p : PoseEstimatorParam.IntParam.values()) {
      assertTrue(p.defaultValue() >= p.min() && p.defaultValue() <= p.max(), "Bounds: " + p);
      assertEquals(p.defaultValue(), defaults.get(p));
      if (p.ntKey() != null) {
        String path = kRoot + (p.isAdvanced() ? "/Advanced/" : "/") + p.ntKey();
        assertNotNull(backend.getTunable(path), "Missing tunable for " + p);
      }
    }
    for (PoseEstimatorParam.BoolParam p : PoseEstimatorParam.BoolParam.values()) {
      assertEquals(p.defaultValue(), defaults.get(p));
      String path = kRoot + (p.isAdvanced() ? "/Advanced/" : "/") + p.ntKey();
      assertNotNull(backend.getTunable(path), "Missing tunable for " + p);
    }
  }
}
