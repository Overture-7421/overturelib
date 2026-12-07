// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static edu.wpi.first.units.Units.Meters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.utils.Logging.Destination;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructSubscriber;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** End-to-end routing tests for {@link Logging} through the {@link LogSink} seam and NT4. */
class LoggingTest {
  private static final Pose2d kPose = new Pose2d(1.5, 2.5, Rotation2d.fromDegrees(30));

  private MockLogSink sink;

  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void installSink() {
    sink = new MockLogSink();
    Logging.registerSink(sink);
    Logging.setDefaultDestination(Destination.LOG_ONLY);
  }

  @AfterEach
  void restoreDefaults() {
    Logging.resetSink();
    Logging.setDefaultDestination(Destination.LOG_ONLY);
  }

  private static StructSubscriber<Pose2d> watch(String path) {
    return NetworkTableInstance.getDefault()
        .getStructTopic(path, Pose2d.struct)
        .subscribe(Pose2d.kZero);
  }

  @Test
  void logOnlyWritesToSinkWithoutPublishingToDashboard() {
    String path = "/TestLogging/LogOnly/Pose";
    StructSubscriber<Pose2d> watcher = watch(path);

    Logging.logPose(path, kPose, Destination.LOG_ONLY);

    assertEquals(kPose, sink.structs.get(path));
    assertFalse(watcher.getTopic().exists());
  }

  @Test
  void dashboardOnlyPublishesWithoutWritingToSink() {
    String path = "/TestLogging/DashOnly/Pose";
    StructSubscriber<Pose2d> watcher = watch(path);

    Logging.logPose(path, kPose, Destination.DASHBOARD_ONLY);

    assertEquals(kPose, watcher.get());
    assertTrue(watcher.getTopic().exists());
    assertNull(sink.structs.get(path));
  }

  @Test
  void bothWritesToSinkAndPublishesToDashboard() {
    String path = "/TestLogging/Both/Pose";
    StructSubscriber<Pose2d> watcher = watch(path);

    Logging.logPose(path, kPose, 0.015, Destination.BOTH);

    assertEquals(kPose, sink.structs.get(path));
    assertEquals(0.015, sink.structLatencies.get(path), 1e-9);
    assertEquals(kPose, watcher.get());
  }

  @Test
  void defaultIsLogOnlySoUnmarkedCallsCostNoBandwidth() {
    assertEquals(Destination.LOG_ONLY, Logging.getDefaultDestination());
    String path = "/TestLogging/DefaultLogOnly/Double";
    Logging.logDouble(path, 42.0, "A");
    assertEquals(42.0, sink.doubles.get(path), 1e-9);
    assertEquals("A", sink.doubleUnits.get(path));
    assertFalse(NetworkTableInstance.getDefault().getDoubleTopic(path).exists());
  }

  @Test
  void changingTheDefaultChangesWhereUnmarkedCallsGo() {
    String path = "/TestLogging/Default/Pose";
    StructSubscriber<Pose2d> watcher = watch(path);

    Logging.setDefaultDestination(Destination.DASHBOARD_ONLY);
    Logging.logPose(path, kPose);

    assertEquals(kPose, watcher.get(), "flipping the default should not need a call site change");
    assertNull(sink.structs.get(path));
  }

  @Test
  void pathIsUsedVerbatimIncludingTheLeadingSlash() {
    String path = "/TestLogging/Verbatim/Pose";
    Logging.logPose(path, kPose, Destination.BOTH);

    assertTrue(
        NetworkTableInstance.getDefault().getStructTopic(path, Pose2d.struct).exists(),
        "topic should exist at exactly the path given");
    assertEquals(kPose, sink.structs.get(path));
  }

  @Test
  void measuresPublishInBaseUnitsAndRecordToSink() {
    String path = "/TestLogging/Units/Distance";
    var watcher = NetworkTableInstance.getDefault().getDoubleTopic(path).subscribe(0.0);

    Logging.logValue(path, Meters.of(2.5), Destination.BOTH);

    assertEquals(2.5, watcher.get(), 1e-9);
    assertEquals(Meters.of(2.5), sink.measures.get(path));
  }

  @Test
  void repeatedLoggingKeepsPublishingTheLatestValue() {
    String path = "/TestLogging/Repeat/Pose";
    StructSubscriber<Pose2d> watcher = watch(path);

    for (int i = 0; i < 50; i++) {
      Logging.logPose(path, new Pose2d(i, 0, Rotation2d.kZero), Destination.BOTH);
    }

    assertEquals(49.0, watcher.get().getX(), 1e-9);
    assertEquals(49.0, ((Pose2d) sink.structs.get(path)).getX(), 1e-9);
  }
}
