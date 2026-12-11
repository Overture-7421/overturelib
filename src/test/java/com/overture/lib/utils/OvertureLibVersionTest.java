// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Tests for {@link OvertureLibVersion} build-metadata embedding and startup telemetry. */
class OvertureLibVersionTest {
  private MockLogSink sink;

  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    sink = new MockLogSink();
    Logging.registerSink(sink);
  }

  @AfterEach
  void tearDown() {
    Logging.resetSink();
  }

  @Test
  void classpathMetadataIsEmbeddedAndNonEmpty() {
    assertFalse(OvertureLibVersion.version().isBlank());
    assertNotEquals("unknown", OvertureLibVersion.version());
    assertFalse(OvertureLibVersion.gitSha().isBlank());
    assertNotEquals("unknown", OvertureLibVersion.gitSha());
    assertFalse(OvertureLibVersion.gitBranch().isBlank());
    assertNotEquals("unknown", OvertureLibVersion.gitBranch());
    assertTrue(OvertureLibVersion.summary().contains(OvertureLibVersion.version()));
    assertTrue(OvertureLibVersion.summary().contains(OvertureLibVersion.gitSha()));
  }

  @Test
  void parseHandlesValidAndMissingProperties() {
    String raw = "version=2026.5.14-2027backport\ngitSha=abc1234\ngitBranch=swerve-dynamics-2026\n";
    OvertureLibVersion.BuildInfo parsed =
        OvertureLibVersion.parse(new ByteArrayInputStream(raw.getBytes(StandardCharsets.UTF_8)));
    assertEquals("2026.5.14-2027backport", parsed.version());
    assertEquals("abc1234", parsed.gitSha());
    assertEquals("swerve-dynamics-2026", parsed.gitBranch());

    OvertureLibVersion.BuildInfo fallback = OvertureLibVersion.parse(null);
    assertEquals("unknown", fallback.version());
    assertEquals("unknown", fallback.gitSha());
    assertEquals("unknown", fallback.gitBranch());
  }

  @Test
  void startLoggingPublishesVersionTelemetryToBothLogAndNetworkTables() {
    Logging.startLogging(false);

    assertEquals(OvertureLibVersion.version(), sink.strings.get("/OvertureLib/Version"));
    assertEquals(OvertureLibVersion.gitSha(), sink.strings.get("/OvertureLib/GitSha"));
    assertEquals(OvertureLibVersion.gitBranch(), sink.strings.get("/OvertureLib/GitBranch"));

    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    assertEquals(
        OvertureLibVersion.version(),
        nt.getStringTopic("/OvertureLib/Version").subscribe("").get());
    assertEquals(
        OvertureLibVersion.gitSha(), nt.getStringTopic("/OvertureLib/GitSha").subscribe("").get());
    assertEquals(
        OvertureLibVersion.gitBranch(),
        nt.getStringTopic("/OvertureLib/GitBranch").subscribe("").get());
  }
}
