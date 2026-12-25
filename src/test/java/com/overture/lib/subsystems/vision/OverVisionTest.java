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
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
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
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class OverVisionTest {
  private static Field kField;

  private MockTunableBackend tunableBackend;
  private MockLogSink logSink;

  @BeforeAll
  static void loadField() {
    HAL.initialize();
    kField = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  }

  @BeforeEach
  void setUp() {
    TunableRegistry.reset();
    tunableBackend = new MockTunableBackend();
    TunableRegistry.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    TunableRegistry.reset();
    Logging.resetSink();
  }

  private static final class FakeChassis implements OverVision.ChassisBridge {
    Pose2d currentPose = Pose2d.ZERO;
    final Map<Double, Pose2d> historicalPoses = new HashMap<>();
    ChassisVelocities speeds = new ChassisVelocities();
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
    public ChassisVelocities getCurrentSpeeds() {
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

  private static final class FakeLimelight implements LimelightVisionCamera.Source {
    final List<double[]> pushedPoses = new ArrayList<>();
    final List<Integer> imuModes = new ArrayList<>();
    final List<Double> alphas = new ArrayList<>();
    int lastThrottle = -1;
    double lastYawOrientationDeg = Double.NaN;
    int orientationCalls = 0;
    int mt1Polls = 0;
    LimelightVisionCamera.LimelightFrame mt1;
    LimelightVisionCamera.LimelightFrame mt2;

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
      orientationCalls++;
    }

    @Override
    public LimelightVisionCamera.LimelightFrame getMegaTag1() {
      mt1Polls++;
      return mt1;
    }

    @Override
    public LimelightVisionCamera.LimelightFrame getMegaTag2() {
      return mt2;
    }
  }

  private static final class FakePhoton implements PhotonVisionCamera.Source {
    Transform3d lastTransform;
    final List<Rotation2d> addedHeadings = new ArrayList<>();
    final List<Rotation2d> resetHeadings = new ArrayList<>();
    SingleTagStrategy lastRequestedStrategy;
    List<PhotonVisionCamera.SolvedFrame> nextFrames = List.of();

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
    public List<PhotonVisionCamera.SolvedFrame> pollUnreadFrames(SingleTagStrategy strategy) {
      lastRequestedStrategy = strategy;
      List<PhotonVisionCamera.SolvedFrame> out = nextFrames;
      nextFrames = List.of();
      return out;
    }
  }

  private static final class FakeFactory implements OverVision.CameraFactory {
    final Map<String, FakeLimelight> limelights = new HashMap<>();
    final Map<String, FakePhoton> photons = new HashMap<>();

    @Override
    public VisionCamera create(
        CameraConfig config,
        OverVision.Defaults defaults,
        Field tagLayout,
        Transform3d initialRobotToCamera) {
      return switch (config) {
        case CameraConfig.Limelight llCfg -> {
          FakeLimelight ll = new FakeLimelight();
          limelights.put(llCfg.getName(), ll);
          yield LimelightVisionCamera.fromConfig(
              llCfg, defaults, tagLayout, initialRobotToCamera, ll);
        }
        case CameraConfig.Photon pvCfg -> {
          FakePhoton pv = new FakePhoton();
          pv.lastTransform = initialRobotToCamera;
          photons.put(pvCfg.getName(), pv);
          yield PhotonVisionCamera.fromConfig(pvCfg, defaults, tagLayout, initialRobotToCamera, pv);
        }
      };
    }
  }

  @Test
  void pushesLimelightPoseWithSignFlipsAndRePushesOnlyWhenMovingCameraTransformChanges() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();

    AtomicReference<Transform3d> turretTransform =
        new AtomicReference<>(
            new Transform3d(
                -0.34,
                0.05,
                0.38,
                new Rotation3d(
                    UnitConversions.degreesToRadians(2.0),
                    UnitConversions.degreesToRadians(-15.0),
                    UnitConversions.degreesToRadians(180.0))));

    CameraConfig llCfg =
        CameraConfig.limelight("limelight-turret", turretTransform::get)
            .withModel(LimelightModel.LL4);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            () -> false,
            () -> true,
            () -> 1.0);

    FakeLimelight ll = factory.limelights.get("limelight-turret");
    assertEquals(1, ll.pushedPoses.size());
    assertArrayEquals(
        new double[] {-0.34, -0.05, 0.38, -2.0, 15.0, -180.0}, ll.pushedPoses.get(0), 1e-9);
    assertEquals(List.of(1), ll.imuModes);

    vision.periodic();
    assertEquals(1, ll.pushedPoses.size());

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
    AtomicBoolean enabled = new AtomicBoolean(false);
    AtomicBoolean throttleSwitch = new AtomicBoolean(true);

    CameraConfig llCfg =
        CameraConfig.limelight("limelight-left", Transform3d.ZERO)
            .withMode(LimelightMode.MEGA_TAG_2)
            .withModel(LimelightModel.LL4);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            enabled::get,
            throttleSwitch::get,
            () -> 5.0);

    FakeLimelight ll = factory.limelights.get("limelight-left");

    ll.mt1 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(25.0)),
            4.95,
            1,
            2.2,
            new LimelightVisionCamera.RawTagObservation[] {
              new LimelightVisionCamera.RawTagObservation(1, 2.2, 0.05)
            });
    vision.periodic();
    assertEquals(200, ll.lastThrottle);
    assertEquals(1, chassis.received.size());
    assertFalse(chassis.received.get(0).headingTrusted());

    vision.periodic();
    assertEquals(1, chassis.received.size());

    throttleSwitch.set(false);
    ll.mt1 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(2.1, 1.0, Rotation2d.fromDegrees(25.0)),
            4.98,
            2,
            2.0,
            new LimelightVisionCamera.RawTagObservation[] {
              new LimelightVisionCamera.RawTagObservation(1, 2.0, 0.02),
              new LimelightVisionCamera.RawTagObservation(2, 2.0, 0.02)
            });
    vision.periodic();
    assertEquals(0, ll.lastThrottle);
    assertEquals(2, chassis.received.size());
    assertTrue(chassis.received.get(1).headingTrusted());

    enabled.set(true);
    ll.mt2 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(2.2, 1.1, Rotation2d.fromDegrees(0.0)),
            4.99,
            3,
            1.8,
            new LimelightVisionCamera.RawTagObservation[] {
              new LimelightVisionCamera.RawTagObservation(1, 1.8, 0.01),
              new LimelightVisionCamera.RawTagObservation(2, 1.8, 0.01),
              new LimelightVisionCamera.RawTagObservation(3, 1.8, 0.01)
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

    CameraConfig llCfg =
        CameraConfig.limelight("limelight-main", Transform3d.ZERO)
            .withYawCorrectionThresholdDegrees(5.0)
            .withYawCorrectionMinTags(2)
            .withYawCorrectionMinStreak(3)
            .withYawCorrectionMaxSpeedMetersPerSecond(0.5);
    CameraConfig pvCfg =
        CameraConfig.photon("photon-aux", Transform3d.ZERO)
            .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg, pvCfg),
            factory,
            () -> true,
            () -> true,
            () -> 10.0);

    FakeLimelight ll = factory.limelights.get("limelight-main");
    FakePhoton pv = factory.photons.get("photon-aux");

    chassis.currentPose = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(10.0));
    for (int i = 1; i <= 3; i++) {
      double sampleTs = 9.90 + i * 0.02;
      chassis.historicalPoses.put(sampleTs, new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(0.0)));
      ll.mt1 =
          new LimelightVisionCamera.LimelightFrame(
              new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(20.0)),
              sampleTs,
              2,
              1.8,
              new LimelightVisionCamera.RawTagObservation[0]);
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

    CameraConfig llCfg = CameraConfig.limelight("ll", Transform3d.ZERO);
    CameraConfig pvCfg =
        CameraConfig.photon("pv", Transform3d.ZERO)
            .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE)
            .withTrustScale(1.5);

    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg, pvCfg),
            factory,
            () -> true,
            () -> true,
            () -> 20.0);

    FakeLimelight ll = factory.limelights.get("ll");
    FakePhoton pv = factory.photons.get("pv");

    ll.mt2 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(3.0, 2.0, Rotation2d.ZERO),
            19.96,
            2,
            2.0,
            new LimelightVisionCamera.RawTagObservation[] {
              new LimelightVisionCamera.RawTagObservation(1, 2.0, 0.02)
            });
    pv.nextFrames =
        List.of(
            new PhotonVisionCamera.SolvedFrame(
                new Pose3d(new Pose2d(2.9, 2.0, Rotation2d.ZERO)),
                19.91,
                false,
                true,
                List.of(new PhotonVisionCamera.TargetObservation(1, Transform3d.ZERO, 0.05))));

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
    assertEquals(new Pose2d(2.9, 2.0, Rotation2d.ZERO), logSink.structs.get("/Vision/pv/Pose"));
    assertEquals(new Pose2d(3.0, 2.0, Rotation2d.ZERO), logSink.structs.get("/Vision/ll/Pose"));

    TunableRegistry.update();
    assertEquals(0.03, tunableBackend.getDouble("/Vision/ll/LearnedOffset/X"), 1e-9);
    assertEquals(-0.02, tunableBackend.getDouble("/Vision/ll/LearnedOffset/Y"), 1e-9);
    assertEquals(0.01, tunableBackend.getDouble("/Vision/ll/LearnedOffset/Yaw"), 1e-9);

    tunableBackend.setBoolean("/Vision/ll/Enabled", false);
    tunableBackend.setDouble("/Vision/pv/TrustScale", 2.5);
    TunableRegistry.update();
    assertFalse(vision.isCameraEnabled("ll"));
    assertEquals(2.5, vision.getCameraTrustScale("pv"), 1e-9);

    vision.setEnabled(false);
    ll.mt2 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(4.0, 2.0, Rotation2d.ZERO),
            19.99,
            2,
            2.0,
            new LimelightVisionCamera.RawTagObservation[0]);
    vision.periodic();
    assertEquals(2, chassis.received.size());

    assertThrows(
        IllegalArgumentException.class,
        () ->
            new OverVision(
                kField,
                chassis,
                new OverVision.Defaults(),
                List.of(llCfg, llCfg),
                factory,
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

    CameraConfig.Limelight orig =
        CameraConfig.limelight("cam", Transform3d.ZERO)
            .withModel(LimelightModel.LL4)
            .withTrustScale(2.0)
            .withEnabled(true);
    CameraConfig.Limelight copy = orig.copy();
    orig.withModel(LimelightModel.LL3G).withTrustScale(0.3).withEnabled(false);
    assertEquals(LimelightModel.LL4, copy.getModel());
    assertEquals(2.0, copy.getTrustScale(), 1e-9);
    assertTrue(copy.isEnabled());
  }

  @Test
  void megaTag2SkipsMegaTag1NetworkTablePollWhenMovingFasterThanWatchdogLimit() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();
    CameraConfig llCfg =
        CameraConfig.limelight("ll", Transform3d.ZERO)
            .withModel(LimelightModel.LL4)
            .withYawCorrectionMaxSpeedMetersPerSecond(0.5);
    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            () -> true,
            () -> true,
            () -> 10.0);
    FakeLimelight ll = factory.limelights.get("ll");
    ll.mt2 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(2.0, 2.0, Rotation2d.ZERO),
            10.0,
            2,
            1.8,
            new LimelightVisionCamera.RawTagObservation[0]);

    // Moving at 2.0 m/s (> 0.5 m/s watchdog ceiling): skips MT1 poll completely.
    chassis.speeds = new ChassisVelocities(2.0, 0.0, 0.0);
    vision.periodic();
    assertEquals(0, ll.mt1Polls);
    assertEquals(1, chassis.received.size());

    // Slowed below 0.5 m/s: watchdog polls MT1 normally.
    chassis.speeds = new ChassisVelocities(0.1, 0.0, 0.0);
    ll.mt2 =
        new LimelightVisionCamera.LimelightFrame(
            new Pose2d(2.1, 2.0, Rotation2d.ZERO),
            10.04,
            2,
            1.8,
            new LimelightVisionCamera.RawTagObservation[0]);
    vision.periodic();
    assertEquals(1, ll.mt1Polls);
  }

  @Test
  void setRobotOrientationIsThrottledWhileDisabledAndRunsEveryPollWhenEnabled() {
    FakeChassis chassis = new FakeChassis();
    FakeFactory factory = new FakeFactory();
    AtomicBoolean enabled = new AtomicBoolean(false);
    CameraConfig llCfg =
        CameraConfig.limelight("ll", Transform3d.ZERO).withModel(LimelightModel.LL4);
    OverVision vision =
        new OverVision(
            kField,
            chassis,
            new OverVision.Defaults(),
            List.of(llCfg),
            factory,
            enabled::get,
            () -> true,
            () -> 1.0);
    FakeLimelight ll = factory.limelights.get("ll");

    // Disabled + throttleWhenDisabled=true: 10 polls should only push orientation twice (ticks 0,
    // 5).
    for (int i = 0; i < 10; i++) {
      vision.periodic();
    }
    assertEquals(2, ll.orientationCalls);

    // Enabled (not throttled): every poll pushes orientation.
    enabled.set(true);
    for (int i = 0; i < 5; i++) {
      vision.periodic();
    }
    assertEquals(7, ll.orientationCalls);
  }
}
