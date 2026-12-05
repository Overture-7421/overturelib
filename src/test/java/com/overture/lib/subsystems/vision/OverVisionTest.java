// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.tunables.MockTunableBackend;
import com.overture.lib.tunables.TunableRegistry;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class OverVisionTest {
  private static AprilTagFieldLayout kField;

  private MockTunableBackend tunableBackend;

  @BeforeAll
  static void loadField() {
    kField = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
  }

  @BeforeEach
  void setUp() {
    TunableRegistry.reset();
    tunableBackend = new MockTunableBackend();
    TunableRegistry.registerBackend("", tunableBackend);
  }

  @AfterEach
  void tearDown() {
    TunableRegistry.reset();
  }

  private static final class FakeChassis implements OverVision.ChassisBridge {
    Pose2d currentPose = Pose2d.kZero;
    final Map<Double, Pose2d> historicalPoses = new HashMap<>();
    ChassisSpeeds speeds = new ChassisSpeeds();
    final List<Double> headingSnapsDeg = new ArrayList<>();
    final List<VisionMeasurement> received = new ArrayList<>();
    final Map<Integer, SlipAwarePoseEstimator.CameraOffset> offsets = new HashMap<>();

    @Override
    public Pose2d getEstimatedPose() {
      return currentPose;
    }

    @Override
    public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
      return Optional.ofNullable(historicalPoses.get(timestampSeconds));
    }

    @Override
    public ChassisSpeeds getCurrentSpeeds() {
      return speeds;
    }

    @Override
    public void resetHeading(double angleDegrees) {
      headingSnapsDeg.add(angleDegrees);
      currentPose = new Pose2d(currentPose.getTranslation(), Rotation2d.fromDegrees(angleDegrees));
    }

    @Override
    public boolean addVisionMeasurement(VisionMeasurement measurement) {
      received.add(measurement);
      return true;
    }

    @Override
    public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
      return offsets.getOrDefault(cameraId, SlipAwarePoseEstimator.CameraOffset.ZERO);
    }
  }

  private static final class FakeLimelight implements OverVision.LimelightSource {
    final List<double[]> pushedPoses = new ArrayList<>();
    final List<Integer> imuModes = new ArrayList<>();
    final List<Double> alphas = new ArrayList<>();
    int lastThrottle = -1;
    double lastYawOrientationDeg = Double.NaN;
    OverVision.LimelightFrame mt1;
    OverVision.LimelightFrame mt2;

    @Override
    public void setCameraPoseRobotSpace(
        double forward,
        double sideRight,
        double up,
        double rollDeg,
        double pitchDeg,
        double yawDeg) {
      pushedPoses.add(new double[] {forward, sideRight, up, rollDeg, pitchDeg, yawDeg});
    }

    @Override
    public void setImuMode(int mode) {
      imuModes.add(mode);
    }

    @Override
    public void setImuAssistAlpha(double alpha) {
      alphas.add(alpha);
    }

    @Override
    public void setThrottle(int throttle) {
      lastThrottle = throttle;
    }

    @Override
    public void setRobotOrientation(double yawDegrees) {
      lastYawOrientationDeg = yawDegrees;
    }

    @Override
    public OverVision.LimelightFrame getMegaTag1() {
      return mt1;
    }

    @Override
    public OverVision.LimelightFrame getMegaTag2() {
      return mt2;
    }
  }

  private static final class FakePhoton implements OverVision.PhotonSource {
    Transform3d lastTransform;
    final List<Rotation2d> addedHeadings = new ArrayList<>();
    final List<Rotation2d> resetHeadings = new ArrayList<>();
    SingleTagStrategy lastRequestedStrategy;
    List<OverVision.PhotonSolvedFrame> nextFrames = List.of();

    @Override
    public void setRobotToCameraTransform(Transform3d robotToCamera) {
      lastTransform = robotToCamera;
    }

    @Override
    public void addHeadingData(double timestampSeconds, Rotation2d heading) {
      addedHeadings.add(heading);
    }

    @Override
    public void resetHeadingData(double timestampSeconds, Rotation2d heading) {
      resetHeadings.add(heading);
    }

    @Override
    public List<OverVision.PhotonSolvedFrame> pollUnreadFrames(SingleTagStrategy strategy) {
      lastRequestedStrategy = strategy;
      List<OverVision.PhotonSolvedFrame> out = nextFrames;
      nextFrames = List.of();
      return out;
    }
  }

  private static final class FakeTelemetry implements OverVision.VisionTelemetry {
    final List<String> loggedPosePaths = new ArrayList<>();
    final Map<String, Pose3d[]> loggedTargets = new HashMap<>();

    @Override
    public void logPose(String path, Pose2d pose, double latencySeconds) {
      loggedPosePaths.add(path);
    }

    @Override
    public void logTargetPoses(String path, Pose3d[] poses) {
      loggedTargets.put(path, poses);
    }
  }

  private static final class FakeFactory implements OverVision.CameraSourceFactory {
    final Map<String, FakeLimelight> limelights = new HashMap<>();
    final Map<String, FakePhoton> photons = new HashMap<>();

    @Override
    public OverVision.LimelightSource createLimelight(String cameraName) {
      FakeLimelight ll = new FakeLimelight();
      limelights.put(cameraName, ll);
      return ll;
    }

    @Override
    public OverVision.PhotonSource createPhoton(
        String cameraName, AprilTagFieldLayout tagLayout, Transform3d initialRobotToCamera) {
      FakePhoton pv = new FakePhoton();
      pv.lastTransform = initialRobotToCamera;
      photons.put(cameraName, pv);
      return pv;
    }
  }

  @Test
  void pushesLimelightPoseWithSignFlipsAndRePushesOnlyWhenMovingCameraTransformChanges() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();
    FakeTelemetry telemetry = new FakeTelemetry();

    AtomicReference<Transform3d> turretTransform =
        new AtomicReference<>(
            new Transform3d(
                -0.34,
                0.05,
                0.38,
                new Rotation3d(
                    Units.degreesToRadians(2.0),
                    Units.degreesToRadians(-15.0),
                    Units.degreesToRadians(180.0))));

    CameraConfig llCfg =
        new CameraConfig("limelight-turret", CameraKind.LIMELIGHT, turretTransform::get)
            .withLimelightModel(LimelightModel.LL4);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            telemetry,
            () -> false,
            () -> true,
            () -> 1.0);

    FakeLimelight ll = factory.limelights.get("limelight-turret");
    assertEquals(1, ll.pushedPoses.size());
    assertArrayEquals(
        new double[] {-0.34, -0.05, 0.38, -2.0, 15.0, -180.0}, ll.pushedPoses.get(0), 1e-9);
    assertEquals(List.of(1), ll.imuModes);

    // Same transform on periodic -> does NOT re-push over NetworkTables
    vision.periodic();
    assertEquals(1, ll.pushedPoses.size());

    // Moving turret updates supplier -> pushes updated pose once
    turretTransform.set(new Transform3d(-0.34, -0.10, 0.38, new Rotation3d(0.0, 0.0, 0.0)));
    vision.periodic();
    assertEquals(2, ll.pushedPoses.size());
    assertArrayEquals(
        new double[] {-0.34, 0.10, 0.38, 0.0, -0.0, -0.0}, ll.pushedPoses.get(1), 1e-9);
  }

  @Test
  void handlesImuModeThrottleMt1WhileDisabledMt2WhileEnabledAndHeadingTrustRules() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();
    FakeTelemetry telemetry = new FakeTelemetry();
    AtomicBoolean enabled = new AtomicBoolean(false);
    AtomicBoolean throttleSwitch = new AtomicBoolean(true);

    CameraConfig llCfg =
        new CameraConfig("limelight-left", CameraKind.LIMELIGHT, Transform3d.kZero)
            .withLimelightMode(LimelightMode.MEGA_TAG_2)
            .withLimelightModel(LimelightModel.LL4);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            telemetry,
            enabled::get,
            throttleSwitch::get,
            () -> 5.0);

    FakeLimelight ll = factory.limelights.get("limelight-left");

    // Disabled + throttle switch ON -> throttle=200, consumes MegaTag1.
    // 1-tag MT1 must NOT trust heading; 2-tag MT1 DOES trust heading.
    ll.mt1 =
        new OverVision.LimelightFrame(
            new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(25.0)),
            4.95,
            1,
            2.2,
            new OverVision.RawTagObservation[] {new OverVision.RawTagObservation(1, 2.2, 0.05)});
    vision.periodic();
    assertEquals(200, ll.lastThrottle);
    assertEquals(1, chassis.received.size());
    assertFalse(chassis.received.get(0).headingTrusted());

    // Duplicate timestamp is ignored rather than re-fused
    vision.periodic();
    assertEquals(1, chassis.received.size());

    // Turn throttle switch OFF while still disabled -> throttle=0, 2-tag MT1 trusts heading
    throttleSwitch.set(false);
    ll.mt1 =
        new OverVision.LimelightFrame(
            new Pose2d(2.1, 1.0, Rotation2d.fromDegrees(25.0)),
            4.98,
            2,
            2.0,
            new OverVision.RawTagObservation[] {
              new OverVision.RawTagObservation(1, 2.0, 0.02),
              new OverVision.RawTagObservation(2, 2.0, 0.02)
            });
    vision.periodic();
    assertEquals(0, ll.lastThrottle);
    assertEquals(2, chassis.received.size());
    assertTrue(chassis.received.get(1).headingTrusted());

    // Transition to enabled -> IMU mode 4, consumes MegaTag2 with LL4 3ms yaw lag & untrusted yaw
    enabled.set(true);
    ll.mt2 =
        new OverVision.LimelightFrame(
            new Pose2d(2.2, 1.1, Rotation2d.fromDegrees(0.0)),
            4.99,
            3,
            1.8,
            new OverVision.RawTagObservation[] {
              new OverVision.RawTagObservation(1, 1.8, 0.01),
              new OverVision.RawTagObservation(2, 1.8, 0.01),
              new OverVision.RawTagObservation(3, 1.8, 0.01)
            });
    vision.periodic();
    assertEquals(List.of(1, 4), ll.imuModes);
    assertEquals(3, chassis.received.size());
    VisionMeasurement mt2Meas = chassis.received.get(2);
    assertFalse(mt2Meas.headingTrusted());
    assertEquals(0.003, mt2Meas.yawLatencySeconds(), 1e-9);
  }

  @Test
  void megaTag1YawWatchdogTimeAlignsCarriesRotationForwardAndResetsPhotonHeadingBuffer() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();
    FakeTelemetry telemetry = new FakeTelemetry();

    CameraConfig llCfg =
        new CameraConfig("limelight-main", CameraKind.LIMELIGHT, Transform3d.kZero)
            .withYawCorrectionThresholdDegrees(5.0)
            .withYawCorrectionMinTags(2)
            .withYawCorrectionMinStreak(3)
            .withYawCorrectionMaxSpeedMetersPerSecond(0.5);
    CameraConfig pvCfg =
        new CameraConfig("photon-aux", CameraKind.PHOTON_VISION, Transform3d.kZero)
            .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg, pvCfg),
            factory,
            telemetry,
            () -> true,
            () -> true,
            () -> 10.0);

    FakeLimelight ll = factory.limelights.get("limelight-main");
    FakePhoton pv = factory.photons.get("photon-aux");

    // Robot was at 0 deg at sample timestamps 9.90..9.94, and has turned +10 deg since sample
    // (current fused pose is +10 deg), while MT1 says robot was actually at +20 deg at sample time!
    // Expected snapped heading now = 20 + (10 - 0) = 30 deg.
    chassis.currentPose = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(10.0));
    for (int i = 1; i <= 3; i++) {
      double sampleTs = 9.90 + i * 0.02;
      chassis.historicalPoses.put(sampleTs, new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(0.0)));
      ll.mt1 =
          new OverVision.LimelightFrame(
              new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(20.0)),
              sampleTs,
              2,
              1.8,
              new OverVision.RawTagObservation[0]);
      vision.periodic();
      if (i < 3) {
        assertTrue(chassis.headingSnapsDeg.isEmpty());
      }
    }

    assertEquals(1, chassis.headingSnapsDeg.size());
    assertEquals(30.0, chassis.headingSnapsDeg.get(0), 1e-6);
    assertEquals(1, pv.resetHeadings.size());
    assertEquals(30.0, pv.resetHeadings.get(0).getDegrees(), 1e-6);
  }

  @Test
  void ordersMeasurementsAcrossCamerasByTimestampSupportsEnableDisableAndPublishesTunables() {
    FakeChassis chassis = new FakeChassis();
    chassis.offsets.put(0, new SlipAwarePoseEstimator.CameraOffset(0.03, -0.02, 0.01));
    FakeFactory factory = new FakeFactory();
    FakeTelemetry telemetry = new FakeTelemetry();

    CameraConfig llCfg = new CameraConfig("ll", CameraKind.LIMELIGHT, Transform3d.kZero);
    CameraConfig pvCfg =
        new CameraConfig("pv", CameraKind.PHOTON_VISION, Transform3d.kZero)
            .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE)
            .withTrustScale(1.5);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg, pvCfg),
            factory,
            telemetry,
            () -> true,
            () -> true,
            () -> 20.0);

    FakeLimelight ll = factory.limelights.get("ll");
    FakePhoton pv = factory.photons.get("pv");

    // Limelight frame is at t=19.96, Photon frame is earlier at t=19.91: Photon must be fed first!
    ll.mt2 =
        new OverVision.LimelightFrame(
            new Pose2d(3.0, 2.0, Rotation2d.kZero),
            19.96,
            2,
            2.0,
            new OverVision.RawTagObservation[] {new OverVision.RawTagObservation(1, 2.0, 0.02)});
    pv.nextFrames =
        List.of(
            new OverVision.PhotonSolvedFrame(
                new Pose3d(new Pose2d(2.9, 2.0, Rotation2d.kZero)),
                19.91,
                false,
                true,
                List.of(new OverVision.PhotonTargetObservation(1, Transform3d.kZero, 0.05))));

    vision.periodic();

    assertEquals(SingleTagStrategy.TRIG_SOLVE, pv.lastRequestedStrategy);
    assertFalse(pv.addedHeadings.isEmpty());
    assertEquals(2, chassis.received.size());
    assertEquals(19.91, chassis.received.get(0).timestampSeconds(), 1e-9);
    assertEquals(1, chassis.received.get(0).cameraId());
    assertFalse(chassis.received.get(0).headingTrusted());
    assertEquals(1.5, chassis.received.get(0).trustScale(), 1e-9);

    assertEquals(19.96, chassis.received.get(1).timestampSeconds(), 1e-9);
    assertEquals(0, chassis.received.get(1).cameraId());
    assertEquals(List.of("/Vision/pv/Pose", "/Vision/ll/Pose"), telemetry.loggedPosePaths);

    // Tunables check: live TrustScale & Enabled per camera + read-only LearnedOffset
    TunableRegistry.update();
    assertEquals(0.03, tunableBackend.getDouble("/Vision/ll/LearnedOffset/X"), 1e-9);
    assertEquals(-0.02, tunableBackend.getDouble("/Vision/ll/LearnedOffset/Y"), 1e-9);
    assertEquals(0.01, tunableBackend.getDouble("/Vision/ll/LearnedOffset/Yaw"), 1e-9);

    tunableBackend.setBoolean("/Vision/ll/Enabled", false);
    tunableBackend.setDouble("/Vision/pv/TrustScale", 2.5);
    TunableRegistry.update();
    assertFalse(vision.isCameraEnabled("ll"));
    assertEquals(2.5, vision.getCameraTrustScale("pv"), 1e-9);

    // System-wide disable stops all polling
    vision.setEnabled(false);
    ll.mt2 =
        new OverVision.LimelightFrame(
            new Pose2d(4.0, 2.0, Rotation2d.kZero),
            19.99,
            2,
            2.0,
            new OverVision.RawTagObservation[0]);
    vision.periodic();
    assertEquals(2, chassis.received.size());

    // Duplicate camera names fail fast
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new OverVision(
                kField,
                chassis,
                new OverVision.Defaults(),
                List.of(llCfg, llCfg),
                factory,
                telemetry,
                () -> false,
                () -> true,
                () -> 0.0));
  }

  @Test
  void cameraConfigAndDefaultsCopyByValue() {
    OverVision.Defaults defaults = new OverVision.Defaults();
    defaults.trustScale = 1.8;
    defaults.yawCorrectionThresholdDegrees = 9.0;
    OverVision.Defaults defaultsCopy = new OverVision.Defaults(defaults);
    defaults.trustScale = 0.5;
    defaults.yawCorrectionThresholdDegrees = 2.0;
    assertEquals(1.8, defaultsCopy.trustScale, 1e-9);
    assertEquals(9.0, defaultsCopy.yawCorrectionThresholdDegrees, 1e-9);

    CameraConfig orig =
        new CameraConfig("cam", CameraKind.LIMELIGHT, Transform3d.kZero)
            .withTrustScale(2.0)
            .withEnabled(true);
    CameraConfig copy = new CameraConfig(orig);
    orig.withTrustScale(0.3).withEnabled(false);
    assertEquals(2.0, copy.getTrustScale(), 1e-9);
    assertTrue(copy.isEnabled());
  }
}
