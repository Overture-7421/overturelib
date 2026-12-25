// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import java.io.IOException;
import java.io.InputStream;
import java.util.Properties;

/**
 * Exposes and logs the OvertureLib build metadata embedded in the library jar at build time
 * (release version, git commit SHA, and git branch).
 *
 * <p>{@link #logTelemetry()} is invoked automatically by {@link Logging#startLogging(boolean)} and
 * on the first tick of {@link com.overture.lib.robots.OvertureLoop#defaultLoop()}, publishing
 * {@code /OvertureLib/Version}, {@code /OvertureLib/GitSha}, and {@code /OvertureLib/GitBranch} to
 * both NetworkTables (captured in wpilogs) and Phoenix SignalLogger (captured in hoot files).
 */
public final class OvertureLibVersion {
  static final String kResourcePath = "/com/overture/lib/overturelib-build.properties";
  private static final String kUnknown = "unknown";

  /**
   * Immutable snapshot of embedded build metadata.
   *
   * @param version OvertureLib release version string
   * @param gitSha short git commit hash
   * @param gitBranch git branch name
   */
  record BuildInfo(String version, String gitSha, String gitBranch) {}

  private static final BuildInfo kInfo = loadFromClasspath();

  /** Utility class; not instantiable. */
  private OvertureLibVersion() {}

  /**
   * Returns the OvertureLib artifact version baked into the jar (for example {@code
   * "2026.5.14-2027backport"}), or {@code "unknown"} if unavailable.
   *
   * @return library version string
   */
  public static String version() {
    return kInfo.version();
  }

  /**
   * Returns the short git commit SHA baked into the jar, or {@code "unknown"} if unavailable.
   *
   * @return short git commit SHA
   */
  public static String gitSha() {
    return kInfo.gitSha();
  }

  /**
   * Returns the git branch name baked into the jar, or {@code "unknown"} if unavailable.
   *
   * @return git branch name
   */
  public static String gitBranch() {
    return kInfo.gitBranch();
  }

  /**
   * Returns a single human-readable build identifier formatted as {@code "<version>
   * (<gitBranch>@<gitSha>)"}.
   *
   * @return formatted build summary
   */
  public static String summary() {
    return kInfo.version() + " (" + kInfo.gitBranch() + "@" + kInfo.gitSha() + ")";
  }

  /**
   * Publishes {@code /OvertureLib/Version}, {@code /OvertureLib/GitSha}, and {@code
   * /OvertureLib/GitBranch} to both NetworkTables (captured in wpilogs) and Phoenix SignalLogger
   * (captured in hoot files). Safe to call multiple times.
   */
  public static void logTelemetry() {
    Logging.logString("/OvertureLib/Version", kInfo.version(), Logging.Destination.BOTH);
    Logging.logString("/OvertureLib/GitSha", kInfo.gitSha(), Logging.Destination.BOTH);
    Logging.logString("/OvertureLib/GitBranch", kInfo.gitBranch(), Logging.Destination.BOTH);
  }

  /** Loads embedded build metadata from {@link #kResourcePath}. */
  private static BuildInfo loadFromClasspath() {
    try (InputStream in = OvertureLibVersion.class.getResourceAsStream(kResourcePath)) {
      return parse(in);
    } catch (IOException ex) {
      return new BuildInfo(kUnknown, kUnknown, kUnknown);
    }
  }

  /** Parses build metadata from {@code in}, falling back to {@code "unknown"} on missing fields. */
  static BuildInfo parse(InputStream in) {
    if (in == null) {
      return new BuildInfo(kUnknown, kUnknown, kUnknown);
    }
    Properties props = new Properties();
    try {
      props.load(in);
    } catch (IOException ex) {
      return new BuildInfo(kUnknown, kUnknown, kUnknown);
    }
    return new BuildInfo(
        clean(props.getProperty("version")),
        clean(props.getProperty("gitSha")),
        clean(props.getProperty("gitBranch")));
  }

  /** Trims a property value and normalizes null/blank values to {@code "unknown"}. */
  private static String clean(String value) {
    if (value == null) {
      return kUnknown;
    }
    String trimmed = value.trim();
    return trimmed.isEmpty() ? kUnknown : trimmed;
  }
}
