// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.tunables.MockTunableBackend;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class VisionApiHelpersTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class StubBridge implements OverVision.ChassisBridge {
    @Override
    public Pose2d getEstimatedPose() {
      return new Pose2d();
    }

    @Override
    public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
      return Optional.empty();
    }

    @Override
    public ChassisSpeeds getCurrentSpeeds() {
      return new ChassisSpeeds();
    }

    @Override
    public void resetHeading(double angleDegrees) {}

    @Override
    public boolean addVisionMeasurement(VisionMeasurement measurement) {
      return true;
    }

    @Override
    public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
      return new SlipAwarePoseEstimator.CameraOffset(0.0, 0.0, 0.0);
    }
  }

  private static final class FakeLimelightSource implements LimelightVisionCamera.Source {
    final List<Integer> pipelinesSet = new ArrayList<>();
    LimelightVisionCamera.LimelightFrame mt2Frame;

    @Override
    public void setCameraPoseRobotSpace(
        double forward,
        double sideRight,
        double up,
        double rollDeg,
        double pitchDeg,
        double yawDeg) {}

    @Override
    public void setImuMode(int mode) {}

    @Override
    public void setImuAssistAlpha(double alpha) {}

    @Override
    public void setThrottle(int throttle) {}

    @Override
    public void setPipelineIndex(int pipelineIndex) {
      pipelinesSet.add(pipelineIndex);
    }

    @Override
    public void setRobotOrientation(double yawDegrees) {}

    @Override
    public LimelightVisionCamera.LimelightFrame getMegaTag1() {
      return null;
    }

    @Override
    public LimelightVisionCamera.LimelightFrame getMegaTag2() {
      return mt2Frame;
    }
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    Tunables.reset();
    tunableBackend = new MockTunableBackend();
    Tunables.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    Tunables.reset();
    Logging.resetSink();
  }

  @Test
  void tracksHasAnyTargetTagCountObservationAgeAndAlliancePipelines() {
    AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    FakeLimelightSource src = new FakeLimelightSource();
    CameraConfig.Limelight cfg =
        CameraConfig.limelight("limelight-front", new Transform3d())
            .withMode(LimelightMode.MEGA_TAG_2)
            .withAlliancePipelines(1, 2);

    double[] now = {10.0};
    boolean[] red = {false};
    try (OverVision vision =
        new OverVision(
            layout,
            new StubBridge(),
            new OverVision.Defaults(),
            List.of(cfg),
            (c, d, l, t) ->
                LimelightVisionCamera.fromConfig((CameraConfig.Limelight) c, d, l, t, src),
            () -> true,
            () -> false,
            () -> now[0],
            () -> red[0])) {
      assertFalse(vision.hasAnyTarget());
      assertEquals(
          Double.POSITIVE_INFINITY, vision.getCameraObservationAgeSeconds("limelight-front"));

      // Poll with Blue alliance & 2 visible tags -> sets pipeline 1 once, reports target.
      src.mt2Frame =
          new LimelightVisionCamera.LimelightFrame(
              new Pose2d(2.0, 2.0, Rotation2d.kZero),
              9.98,
              2,
              2.5,
              new LimelightVisionCamera.RawTagObservation[0]);
      vision.periodic();
      assertEquals(List.of(1), src.pipelinesSet);
      assertTrue(vision.hasAnyTarget());
      assertTrue(vision.hasTarget("limelight-front"));
      assertEquals(2, vision.getCameraTagCount("limelight-front"));
      assertEquals(0.0, vision.getCameraObservationAgeSeconds("limelight-front"), 1e-9);
      assertTrue(logSink.booleans.get("/Vision/HasAnyTarget"));

      // Duplicate frame 0.02 s later still keeps target fresh and doesn't re-write pipeline 1.
      now[0] = 10.02;
      vision.periodic();
      assertEquals(List.of(1), src.pipelinesSet);
      assertTrue(vision.hasAnyTarget());
      assertEquals(0.02, vision.getCameraObservationAgeSeconds("limelight-front"), 1e-9);

      // Alliance flips to Red -> switches pipeline to 2 once.
      red[0] = true;
      now[0] = 10.04;
      vision.periodic();
      assertEquals(List.of(1, 2), src.pipelinesSet);

      // Tag disappears -> clears immediately.
      src.mt2Frame = null;
      now[0] = 10.06;
      vision.periodic();
      assertFalse(vision.hasAnyTarget());
      assertEquals(0, vision.getCameraTagCount("limelight-front"));
      assertFalse(logSink.booleans.get("/Vision/HasAnyTarget"));
    }
  }
}
