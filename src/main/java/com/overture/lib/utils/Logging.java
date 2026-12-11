// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.Measure;
import edu.wpi.first.util.struct.Struct;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.Map;
import java.util.Objects;
import java.util.concurrent.ConcurrentHashMap;

/**
 * One place to send a value, with a choice of where it ends up.
 *
 * <p>The robot has two telemetry systems that never met. Phoenix's {@link SignalLogger} writes hoot
 * files to disk, so anything logged through it is invisible while driving. NetworkTables is live
 * but keeps nothing, so anything sent to the dashboard is gone the moment the robot disables. The
 * result is that what gets recorded is not what you can watch, and what you can watch is not
 * recorded.
 *
 * <p>Every method here takes a {@link Destination} saying which of those you want, so a single call
 * can do both under one path name. That last part matters: correlating a live observation with the
 * recording of it only works if they agree on what the value is called.
 *
 * <h2>Paths</h2>
 *
 * <p>Always start with a slash and use PascalCase segments, no spaces: {@code
 * /Swerve/Chassis/Pose}, {@code /Vision/limelight-up/Pose}, {@code
 * /Controllers/XboxController-0/IsConnected}.
 *
 * <h2>Units</h2>
 *
 * <p>Prefer {@link #logValue(String, Measure)}, which carries the unit into the log for you, over
 * logging a bare double. Where a raw double is unavoidable, pass the unit string rather than the
 * empty string that used to be hard coded here.
 *
 * <p>Phoenix keeps logging every CTRE device signal automatically for as long as {@link
 * #startLogging()} has been called. Nothing in this class affects that; it only decides where the
 * values <i>your own code</i> computes are written.
 */
public final class Logging {
  /**
   * Where a logged value should go.
   *
   * <p>Note that nothing here is thrown away. Once {@link #startLogging()} has run, the data log
   * manager mirrors NetworkTables to disk, so a value published live is recorded in the wpilog even
   * if it never reaches the hoot file. The choice is about what appears on the dashboard and which
   * log a value lands in, not about whether it is kept.
   */
  public enum Destination {
    /**
     * Written to the hoot log beside the CAN signals, and not published. Use for anything high rate
     * you review afterwards rather than watch while driving.
     */
    LOG_ONLY,

    /**
     * Published live, and recorded in the wpilog by way of NetworkTables. Use for values worth
     * watching that do not need to sit next to the CAN signals, such as tuning knobs.
     */
    DASHBOARD_ONLY,

    /**
     * Published live and written to the hoot log. Use for anything you watch while driving and want
     * beside the motor signals afterwards.
     */
    BOTH
  }

  private static final NetworkTableInstance ntInstance = NetworkTableInstance.getDefault();

  // Publishers are cached because creating one per call would leak a NetworkTables entry every
  // loop. Concurrent because logging happens from whatever thread the caller is on.
  private static final Map<String, StructPublisher<?>> structPublishers = new ConcurrentHashMap<>();
  private static final Map<String, StructArrayPublisher<?>> structArrayPublishers =
      new ConcurrentHashMap<>();
  private static final Map<String, DoublePublisher> doublePublishers = new ConcurrentHashMap<>();
  private static final Map<String, BooleanPublisher> booleanPublishers = new ConcurrentHashMap<>();
  private static final Map<String, StringPublisher> stringPublishers = new ConcurrentHashMap<>();

  private static final LogSink kPhoenixSink =
      new LogSink() {
        @Override
        public void start() {
          SignalLogger.start();
        }

        @Override
        public void stop() {
          SignalLogger.stop();
        }

        @Override
        public <T> void writeStruct(String path, Struct<T> struct, T value) {
          SignalLogger.writeStruct(path, struct, value);
        }

        @Override
        public <T> void writeStruct(String path, Struct<T> struct, T value, double latencySeconds) {
          SignalLogger.writeStruct(path, struct, value, latencySeconds);
        }

        @Override
        public <T> void writeStructArray(String path, Struct<T> struct, T[] values) {
          SignalLogger.writeStructArray(path, struct, values);
        }

        @Override
        public void writeValue(String path, Measure<?> value) {
          SignalLogger.writeValue(path, value);
        }

        @Override
        public void writeDouble(String path, double value, String unit) {
          SignalLogger.writeDouble(path, value, unit);
        }

        @Override
        public void writeBoolean(String path, boolean value) {
          SignalLogger.writeBoolean(path, value);
        }

        @Override
        public void writeString(String path, String value) {
          SignalLogger.writeString(path, value);
        }
      };

  private static volatile LogSink logSink = kPhoenixSink;
  private static volatile Destination defaultDestination = Destination.LOG_ONLY;

  /** Utility class; not instantiable. */
  private Logging() {}

  /**
   * Replaces the active log sink. Use this in JUnit tests to capture or suppress log writes without
   * loading Phoenix desktop natives; pair with {@link #resetSink()} in test teardown.
   *
   * @param sink log sink adapter to install
   */
  public static void registerSink(LogSink sink) {
    logSink = Objects.requireNonNull(sink, "sink");
  }

  /**
   * Restores the default Phoenix {@link SignalLogger} sink. Call this in unit test teardown after
   * installing a fake sink with {@link #registerSink(LogSink)}.
   */
  public static void resetSink() {
    logSink = kPhoenixSink;
  }

  /**
   * Sets the destination used by logging calls that omit a {@link Destination} parameter. Defaults
   * to {@link Destination#LOG_ONLY}; switch to {@link Destination#BOTH} during pit debugging to
   * mirror every unmarked signal live to the dashboard without editing call sites.
   *
   * @param destination the destination to use when none is given
   */
  public static void setDefaultDestination(Destination destination) {
    defaultDestination = destination;
  }

  /**
   * Returns the destination used by logging calls that omit a {@link Destination} parameter. Use
   * this when checking whether unmarked logs are currently being published to NetworkTables.
   *
   * @return the current default destination
   */
  public static Destination getDefaultDestination() {
    return defaultDestination;
  }

  /**
   * Starts Phoenix SignalLogger (hoot files) and WPILib DataLogManager (wpilog capturing Driver
   * Station, joysticks, console, and NetworkTables). Call this once in the {@code Robot}
   * constructor so every match and practice session is automatically recorded for AdvantageScope.
   *
   * <pre>{@code
   * public class Robot extends TimedRobot {
   *   public Robot() {
   *     Logging.startLogging();
   *   }
   * }
   * }</pre>
   */
  public static void startLogging() {
    startLogging(true);
  }

  /**
   * Starts Phoenix SignalLogger and optionally WPILib DataLogManager. Call with {@code false} if
   * you only want Phoenix hoot files and want to skip writing a separate wpilog.
   *
   * @param logDriverStation {@code true} to also record Driver Station, gamepads, console, and
   *     NetworkTables into a wpilog alongside the hoot files
   */
  public static void startLogging(boolean logDriverStation) {
    logSink.start();

    if (logDriverStation) {
      // NetworkTables mirroring is left on, which is the data log manager's default. It is
      // tempting to switch off, because it records everything sent to BOTH a second time and means
      // DASHBOARD_ONLY is not really ephemeral. It stays on because the switch is global and the
      // traffic it captures is not only ours: a Limelight is a NetworkTables client, so its raw
      // botpose, tag data and latency land in the wpilog for free, as does PathPlanner's state.
      // Losing that to tidy up an enum would be a poor trade the first time a vision bug needs
      // explaining after a match.
      DataLogManager.start();
      DriverStation.startDataLog(DataLogManager.getLog());
    }

    OvertureLibVersion.logTelemetry();
  }

  /**
   * Stops the Phoenix signal logger (the WPILib data log manager stays active until program exit).
   * Rarely needed on a match robot; useful in bench scripts or controlled capture sessions.
   */
  public static void stopLogging() {
    logSink.stop();
  }

  /* ------------------------------------------------------------------ structs */

  /**
   * Logs any WPILib struct-serializable value (such as {@code Translation2d}, {@code Transform3d},
   * or a custom struct) to the chosen destination. Use this when none of the typed helpers below
   * match your struct type.
   *
   * @param <T> the logged type
   * @param path slash-delimited PascalCase path (e.g. {@code "/Shooter/TargetPoint"})
   * @param struct the struct serializer, for example {@code Translation2d.struct}
   * @param value the value to log
   * @param destination where the value should go
   */
  public static <T> void logStruct(
      String path, Struct<T> struct, T value, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeStruct(path, struct, value);
    }
    if (writesToDashboard(destination)) {
      structPublisher(path, struct).set(value);
    }
  }

  /**
   * Logs any WPILib struct-serializable value using the default destination ({@link
   * #getDefaultDestination()}). Use this for high-rate struct telemetry that usually only needs to
   * be reviewed in post-match logs.
   *
   * @param <T> the logged type
   * @param path slash-delimited PascalCase path
   * @param struct the struct serializer
   * @param value the value to log
   */
  public static <T> void logStruct(String path, Struct<T> struct, T value) {
    logStruct(path, struct, value, defaultDestination);
  }

  /**
   * Logs a struct sample whose capture timestamp was {@code latencySeconds} in the past (only the
   * hoot log stores the backdated timestamp; NetworkTables publishes it as current). Use this for
   * delayed coprocessor outputs like vision results.
   *
   * @param <T> the logged type
   * @param path slash-delimited PascalCase path
   * @param struct the struct serializer
   * @param value the value to log
   * @param latencySeconds how old the sample is, in seconds
   * @param destination where the value should go
   */
  public static <T> void logStruct(
      String path, Struct<T> struct, T value, double latencySeconds, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeStruct(path, struct, value, latencySeconds);
    }
    if (writesToDashboard(destination)) {
      structPublisher(path, struct).set(value);
    }
  }

  /**
   * Logs an array of WPILib struct-serializable values to the chosen destination. Use this for
   * collections visualized together in AdvantageScope, such as detected game pieces or waypoints.
   *
   * @param <T> the logged element type
   * @param path slash-delimited PascalCase path
   * @param struct the struct serializer
   * @param values the array of values to log
   * @param destination where the values should go
   */
  public static <T> void logStructArray(
      String path, Struct<T> struct, T[] values, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeStructArray(path, struct, values);
    }
    if (writesToDashboard(destination)) {
      structArrayPublisher(path, struct).set(values);
    }
  }

  /**
   * Logs an array of WPILib struct-serializable values using the default destination. Use this for
   * post-match analysis of struct arrays that do not need live dashboard rendering.
   *
   * @param <T> the logged element type
   * @param path slash-delimited PascalCase path
   * @param struct the struct serializer
   * @param values the array of values to log
   */
  public static <T> void logStructArray(String path, Struct<T> struct, T[] values) {
    logStructArray(path, struct, values, defaultDestination);
  }

  /* ------------------------------------------------------------------- poses */

  /**
   * Logs a 2D field pose to the chosen destination. Use this to display the robot pose, auto-align
   * target pose, or virtual aim target on the AdvantageScope 2D field.
   *
   * @param path slash-delimited PascalCase path (e.g. {@code "/AutoAlign/TargetPose"})
   * @param pose the 2D pose to log
   * @param destination where the pose should go
   */
  public static void logPose(String path, Pose2d pose, Destination destination) {
    logStruct(path, Pose2d.struct, pose, destination);
  }

  /**
   * Logs a 2D field pose using the default destination. Use this for background pose diagnostics
   * meant primarily for post-match log review.
   *
   * @param path slash-delimited PascalCase path
   * @param pose the 2D pose to log
   */
  public static void logPose(String path, Pose2d pose) {
    logStruct(path, Pose2d.struct, pose, defaultDestination);
  }

  /**
   * Logs a 2D pose captured {@code latencySeconds} ago. Use this when logging raw camera pose
   * estimates so they line up accurately with chassis odometry in AdvantageScope.
   *
   * @param path slash-delimited PascalCase path
   * @param pose the 2D pose to log
   * @param latencySeconds how old the sample is, in seconds
   * @param destination where the pose should go
   */
  public static void logPose(
      String path, Pose2d pose, double latencySeconds, Destination destination) {
    logStruct(path, Pose2d.struct, pose, latencySeconds, destination);
  }

  /**
   * Logs a 3D pose to the chosen destination. Use this for AdvantageScope 3D mechanism components
   * (such as elevator carriages, arms, turrets) or 3D camera/tag poses.
   *
   * @param path slash-delimited PascalCase path
   * @param pose the 3D pose to log
   * @param destination where the pose should go
   */
  public static void logPose(String path, Pose3d pose, Destination destination) {
    logStruct(path, Pose3d.struct, pose, destination);
  }

  /**
   * Logs a 3D pose using the default destination. Use this for 3D pose diagnostics recorded mainly
   * for post-match replay.
   *
   * @param path slash-delimited PascalCase path
   * @param pose the 3D pose to log
   */
  public static void logPose(String path, Pose3d pose) {
    logStruct(path, Pose3d.struct, pose, defaultDestination);
  }

  /**
   * Logs an array of 2D poses to the chosen destination. Use this for trajectory previews, path
   * waypoints, or multiple 2D field targets in AdvantageScope.
   *
   * @param path slash-delimited PascalCase path
   * @param poses the array of 2D poses to log
   * @param destination where the poses should go
   */
  public static void logPoses(String path, Pose2d[] poses, Destination destination) {
    logStructArray(path, Pose2d.struct, poses, destination);
  }

  /**
   * Logs an array of 3D poses to the chosen destination. Use this for currently visible AprilTags,
   * multi-stage 3D articulated mechanisms, or detected 3D game pieces.
   *
   * @param path slash-delimited PascalCase path
   * @param poses the array of 3D poses to log
   * @param destination where the poses should go
   */
  public static void logPoses(String path, Pose3d[] poses, Destination destination) {
    logStructArray(path, Pose3d.struct, poses, destination);
  }

  /**
   * Logs a 2D rotation to the chosen destination. Use this to inspect heading setpoints, turret
   * angles, or gyro readings cleanly in AdvantageScope.
   *
   * @param path slash-delimited PascalCase path
   * @param rotation the rotation to log
   * @param destination where the rotation should go
   */
  public static void logRotation2d(String path, Rotation2d rotation, Destination destination) {
    logStruct(path, Rotation2d.struct, rotation, destination);
  }

  /* ------------------------------------------------------------------ swerve */

  /**
   * Logs a {@link ChassisSpeeds} struct to the chosen destination. Use this when debugging desired
   * vs. measured drivetrain speeds or path-follower velocity commands.
   *
   * @param path slash-delimited PascalCase path
   * @param speeds the chassis velocities to log
   * @param destination where the speeds should go
   */
  public static void logChassisSpeeds(String path, ChassisSpeeds speeds, Destination destination) {
    logStruct(path, ChassisSpeeds.struct, speeds, destination);
  }

  /**
   * Logs all four swerve module velocities as a struct array to the chosen destination. Use this to
   * drive AdvantageScope's swerve module visualizer for measured or commanded wheel vectors.
   *
   * @param path slash-delimited PascalCase path
   * @param states the module velocities to log
   * @param destination where the states should go
   */
  public static void logModuleStates(
      String path, SwerveModuleState[] states, Destination destination) {
    logStructArray(path, SwerveModuleState.struct, states, destination);
  }

  /**
   * Logs all four swerve module positions as a struct array to the chosen destination. Use this for
   * debugging odometry wheel travel and azimuth angles in post-match logs.
   *
   * @param path slash-delimited PascalCase path
   * @param positions the module positions to log
   * @param destination where the positions should go
   */
  public static void logModulePositions(
      String path, SwerveModulePosition[] positions, Destination destination) {
    logStructArray(path, SwerveModulePosition.struct, positions, destination);
  }

  /* ----------------------------------------------------------------- scalars */

  /**
   * Logs a WPILib {@link Measure} with its unit metadata to the chosen destination (the dashboard
   * receives the base-unit magnitude). Prefer this over {@link #logDouble} whenever a subsystem
   * already holds a typed unit such as {@code Angle}, {@code Distance}, or {@code Current}.
   *
   * @param path slash-delimited PascalCase path
   * @param value the measure to log
   * @param destination where the value should go
   */
  public static void logValue(String path, Measure<?> value, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeValue(path, value);
    }
    if (writesToDashboard(destination)) {
      doublePublisher(path).set(value.baseUnitMagnitude());
    }
  }

  /**
   * Logs a WPILib {@link Measure} using the default destination. Use this for routine mechanism
   * telemetry (such as motor current, elevator height, or flywheel RPM) stored in typed units.
   *
   * @param path slash-delimited PascalCase path
   * @param value the measure to log
   */
  public static void logValue(String path, Measure<?> value) {
    logValue(path, value, defaultDestination);
  }

  /**
   * Logs a numeric value together with its unit label to the chosen destination. Use this in
   * subsystem {@code periodic()} methods to publish key numbers (such as target distance, flywheel
   * speed, or arm angle) to both the dashboard and log file.
   *
   * @param path slash-delimited PascalCase path
   * @param value the value to log
   * @param unit the unit label (e.g. {@code "m/s"}, {@code "deg"}, {@code "V"}, or {@code ""})
   * @param destination where the value should go
   */
  public static void logDouble(String path, double value, String unit, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeDouble(path, value, unit);
    }
    if (writesToDashboard(destination)) {
      doublePublisher(path).set(value);
    }
  }

  /**
   * Logs a numeric value together with its unit label using the default destination. Use this for
   * high-rate diagnostic numbers you mainly inspect in AdvantageScope after a match.
   *
   * @param path slash-delimited PascalCase path
   * @param value the value to log
   * @param unit the unit label (e.g. {@code "m"}, {@code "rad/s"}, {@code "A"})
   */
  public static void logDouble(String path, double value, String unit) {
    logDouble(path, value, unit, defaultDestination);
  }

  /**
   * Logs a boolean flag to the chosen destination. Use this for driver-visible status indicators
   * (such as {@code HasGamePiece}, {@code AtSetpoint}, or {@code ReadyToShoot}) or logged triggers.
   *
   * @param path slash-delimited PascalCase path
   * @param value the boolean value to log
   * @param destination where the value should go
   */
  public static void logBoolean(String path, boolean value, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeBoolean(path, value);
    }
    if (writesToDashboard(destination)) {
      booleanPublisher(path).set(value);
    }
  }

  /**
   * Logs a boolean flag using the default destination. Use this for internal state flags recorded
   * primarily for post-match debugging.
   *
   * @param path slash-delimited PascalCase path
   * @param value the boolean value to log
   */
  public static void logBoolean(String path, boolean value) {
    logBoolean(path, value, defaultDestination);
  }

  /**
   * Logs a string to the chosen destination. Use this for readable subsystem state names, active
   * auto selections, or scoring mode labels on the dashboard and in logs.
   *
   * @param path slash-delimited PascalCase path
   * @param value the string value to log
   * @param destination where the value should go
   */
  public static void logString(String path, String value, Destination destination) {
    if (writesToLog(destination)) {
      logSink.writeString(path, value);
    }
    if (writesToDashboard(destination)) {
      stringPublisher(path).set(value);
    }
  }

  /**
   * Logs a string using the default destination. Use this for state-machine labels or diagnostic
   * tags recorded primarily for post-match log analysis.
   *
   * @param path slash-delimited PascalCase path
   * @param value the string value to log
   */
  public static void logString(String path, String value) {
    logString(path, value, defaultDestination);
  }

  /* ---------------------------------------------------------------- internals */

  /** Returns {@code true} when {@code destination} routes values into the signal log sink. */
  static boolean writesToLog(Destination destination) {
    return destination != Destination.DASHBOARD_ONLY;
  }

  /** Returns {@code true} when {@code destination} publishes values to NetworkTables. */
  static boolean writesToDashboard(Destination destination) {
    return destination != Destination.LOG_ONLY;
  }

  /** Returns the cached NetworkTables struct publisher for {@code path}. */
  @SuppressWarnings("unchecked")
  private static <T> StructPublisher<T> structPublisher(String path, Struct<T> struct) {
    return (StructPublisher<T>)
        structPublishers.computeIfAbsent(
            path, key -> ntInstance.getStructTopic(key, struct).publish());
  }

  /** Returns the cached NetworkTables struct-array publisher for {@code path}. */
  @SuppressWarnings("unchecked")
  private static <T> StructArrayPublisher<T> structArrayPublisher(String path, Struct<T> struct) {
    return (StructArrayPublisher<T>)
        structArrayPublishers.computeIfAbsent(
            path, key -> ntInstance.getStructArrayTopic(key, struct).publish());
  }

  /** Returns the cached NetworkTables double publisher for {@code path}. */
  private static DoublePublisher doublePublisher(String path) {
    return doublePublishers.computeIfAbsent(path, key -> ntInstance.getDoubleTopic(key).publish());
  }

  /** Returns the cached NetworkTables boolean publisher for {@code path}. */
  private static BooleanPublisher booleanPublisher(String path) {
    return booleanPublishers.computeIfAbsent(
        path, key -> ntInstance.getBooleanTopic(key).publish());
  }

  /** Returns the cached NetworkTables string publisher for {@code path}. */
  private static StringPublisher stringPublisher(String path) {
    return stringPublishers.computeIfAbsent(path, key -> ntInstance.getStringTopic(key).publish());
  }
}
