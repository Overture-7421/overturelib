// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorConfigGroups.CameraOffsetSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.GateSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.ImuBlendSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.InitSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.OdometrySettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.SlipSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.TiltSettings;
import com.overture.lib.math.PoseEstimatorConfigGroups.VisionSettings;
import com.overture.lib.math.PoseEstimatorParam.BoolParam;
import com.overture.lib.math.PoseEstimatorParam.DoubleParam;
import com.overture.lib.math.PoseEstimatorParam.IntParam;
import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableTable;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import java.util.Arrays;
import java.util.Objects;
import java.util.Optional;

/**
 * Error-state Extended Kalman Filter (ESEKF) pose estimator for swerve drivetrains that detects
 * wheel slip and collisions using IMU linear acceleration, shapes AprilTag measurement noise along
 * each camera's line of sight, replays out-of-order vision frames without discarding newer ones,
 * and learns small per-camera mounting offsets online.
 *
 * <p>Implements {@link ComplexTunable} so tuning parameters and live filter state can be inspected
 * and adjusted under {@code /Tunables} on the dashboard.
 */
public class SlipAwarePoseEstimator implements ComplexTunable {
  private static final double kNominalDtSeconds = 0.02;
  private static final double kMinDtSeconds = 1e-4;
  private static final double kMaxPlausibleDtSeconds = 0.5;
  private static final int kInitialHistoryCapacity = 256;

  /**
   * Learned planar mounting offset for one camera in the robot coordinate frame.
   *
   * <p>Represents the systematic bias observed between this camera's measurements and the fused
   * robot pose. When {@link CameraOffsetSettings#apply()} is enabled, the estimator subtracts the
   * effect of this offset from incoming measurements for that camera.
   *
   * @param xMeters forward (+X) offset in robot coordinates, in meters
   * @param yMeters leftward (+Y) offset in robot coordinates, in meters
   * @param yawRadians yaw offset, in radians
   */
  public record CameraOffset(double xMeters, double yMeters, double yawRadians) {
    /** Zero offset constant. */
    public static final CameraOffset ZERO = new CameraOffset(0.0, 0.0, 0.0);
  }

  /**
   * Descriptor-backed configuration for {@link SlipAwarePoseEstimator}.
   *
   * <p>All defaults, clamping bounds, cross-field invariants, defensive copying, and dashboard
   * tunable bindings derive from {@link PoseEstimatorParam}. Construct with {@link #defaults()} or
   * {@link #builder()}, and inspect snapshots through grouped accessors ({@link #odometry()},
   * {@link #tilt()}, {@link #slip()}, {@link #imuBlend()}, {@link #vision()}, {@link #gates()},
   * {@link #cameraOffsets()}, {@link #init()}).
   */
  public static final class Config {
    /**
     * Immutable backing snapshot swapped atomically on live tunable edits.
     *
     * @param doubles indexed double parameter array
     * @param ints indexed int parameter array
     * @param bools indexed boolean parameter array
     */
    private record Values(double[] doubles, int[] ints, boolean[] bools) {}

    private volatile Values values;

    /** Constructs a validated configuration populated with simulation-tuned defaults. */
    public Config() {
      this(
          PoseEstimatorParam.defaultDoubles(),
          PoseEstimatorParam.defaultInts(),
          PoseEstimatorParam.defaultBools());
    }

    /**
     * Copies another configuration by value and validates all bounds and cross-field invariants.
     *
     * @param other configuration to snapshot
     */
    public Config(Config other) {
      Objects.requireNonNull(other, "other");
      Values snap = other.values;
      double[] d = Arrays.copyOf(snap.doubles, snap.doubles.length);
      int[] i = Arrays.copyOf(snap.ints, snap.ints.length);
      boolean[] b = Arrays.copyOf(snap.bools, snap.bools.length);
      PoseEstimatorParam.clampAll(d, i);
      this.values = new Values(d, i, b);
    }

    /** Constructs a validated config directly from newly allocated backing arrays. */
    Config(double[] doubles, int[] ints, boolean[] bools) {
      PoseEstimatorParam.clampAll(doubles, ints);
      this.values = new Values(doubles, ints, bools);
    }

    /**
     * Returns a configuration with simulation-tuned defaults.
     *
     * @return default estimator configuration
     */
    public static Config defaults() {
      return new Config();
    }

    /**
     * Starts a fluent grouped builder initialized to simulation-tuned defaults.
     *
     * @return new configuration builder
     */
    public static PoseEstimatorConfigBuilder builder() {
      return new PoseEstimatorConfigBuilder();
    }

    /**
     * Starts a fluent builder seeded with this configuration's current values.
     *
     * @return builder initialized from this configuration
     */
    public PoseEstimatorConfigBuilder toBuilder() {
      Values v = values;
      return new PoseEstimatorConfigBuilder(v.doubles, v.ints, v.bools);
    }

    /**
     * Returns construction and reset prior settings.
     *
     * @return immutable init settings view
     */
    public InitSettings init() {
      Values v = values;
      return PoseEstimatorConfigGroups.initOf(v.doubles, v.ints);
    }

    /**
     * Returns wheel and gyro odometry process-noise settings.
     *
     * @return immutable odometry settings view
     */
    public OdometrySettings odometry() {
      return PoseEstimatorConfigGroups.odometryOf(values.doubles);
    }

    /**
     * Returns tilt de-weighting and disabled noise-inflation settings.
     *
     * @return immutable tilt settings view
     */
    public TiltSettings tilt() {
      return PoseEstimatorConfigGroups.tiltOf(values.doubles);
    }

    /**
     * Returns wheel-slip detection thresholds and process-noise inflation gains.
     *
     * @return immutable slip settings view
     */
    public SlipSettings slip() {
      return PoseEstimatorConfigGroups.slipOf(values.doubles);
    }

    /**
     * Returns optional IMU velocity blending settings.
     *
     * @return immutable IMU blend settings view
     */
    public ImuBlendSettings imuBlend() {
      Values v = values;
      return PoseEstimatorConfigGroups.imuBlendOf(v.doubles, v.bools);
    }

    /**
     * Returns AprilTag vision measurement noise and range settings.
     *
     * @return immutable vision settings view
     */
    public VisionSettings vision() {
      return PoseEstimatorConfigGroups.visionOf(values.doubles);
    }

    /**
     * Returns Mahalanobis and Euclidean outlier-gate and crash-recovery settings.
     *
     * @return immutable gate settings view
     */
    public GateSettings gates() {
      Values v = values;
      return PoseEstimatorConfigGroups.gatesOf(v.doubles, v.ints);
    }

    /**
     * Returns online per-camera mounting offset learning and clamping settings.
     *
     * @return immutable camera-offset settings view
     */
    public CameraOffsetSettings cameraOffsets() {
      Values v = values;
      return PoseEstimatorConfigGroups.cameraOffsetsOf(v.doubles, v.bools);
    }

    /** Package-private fast indexed read for one double parameter. */
    double get(DoubleParam param) {
      return values.doubles[param.ordinal()];
    }

    /** Package-private atomic snapshot of the current backing arrays for paired-field reads. */
    Values snapshot() {
      return values;
    }

    /** Package-private fast indexed read for one integer parameter. */
    int get(IntParam param) {
      return values.ints[param.ordinal()];
    }

    /** Package-private fast indexed read for one boolean parameter. */
    boolean get(BoolParam param) {
      return values.bools[param.ordinal()];
    }

    /**
     * Package-private live tunable write: ignores non-finite values, clamps, enforces cross-field
     * invariants on a fresh copy, and publishes the snapshot atomically for concurrent readers.
     */
    synchronized void setLive(DoubleParam param, double value) {
      if (!Double.isFinite(value)) {
        return;
      }
      Values cur = values;
      double[] next = Arrays.copyOf(cur.doubles, cur.doubles.length);
      next[param.ordinal()] = param.clamp(value);
      PoseEstimatorParam.enforceInvariants(next);
      values = new Values(next, cur.ints, cur.bools);
    }

    /** Package-private live tunable write for one integer parameter published atomically. */
    synchronized void setLive(IntParam param, int value) {
      Values cur = values;
      int[] next = Arrays.copyOf(cur.ints, cur.ints.length);
      next[param.ordinal()] = param.clamp(value);
      values = new Values(cur.doubles, next, cur.bools);
    }

    /** Package-private live tunable write for one boolean parameter published atomically. */
    synchronized void setLive(BoolParam param, boolean value) {
      Values cur = values;
      boolean[] next = Arrays.copyOf(cur.bools, cur.bools.length);
      next[param.ordinal()] = value;
      values = new Values(cur.doubles, cur.ints, next);
    }
  }

  private final SwerveDriveKinematics kinematics;
  private final Translation2d[] moduleLocations;
  private final Config config;
  private final PoseHistory history = new PoseHistory(kInitialHistoryCapacity);
  private final SlipDetector slipDetector = new SlipDetector();
  private final OdometryPropagator propagator = new OdometryPropagator();
  private final VisionFusion visionFusion = new VisionFusion();
  private final CameraBiasLearner biasLearner;

  private SwerveModulePosition[] prevModulePositions;
  private Rotation2d prevGyroAngle;
  private double lastUpdateTimestampSec = Double.NaN;
  private long acceptedVisionCount;
  private long rejectedVisionCount;
  private boolean disabled = false;

  private Pose2d poseEstimate;
  private double poseX;
  private double poseY;
  private double poseThetaRad;
  private final double[] P = new double[9];
  private final double[] stepQBody = new double[9];
  private final double[] scratchPose = new double[3];
  private final SlipDetector.StepOutput slipStepOut = new SlipDetector.StepOutput();

  /**
   * Constructs a {@link SlipAwarePoseEstimator} with default configuration. {@code SwerveChassis}
   * creates this internally; construct directly only if building a standalone localization filter
   * or unit test.
   *
   * @param kinematics drivetrain kinematics
   * @param gyroAngle current gyro angle
   * @param modulePositions current swerve module positions
   * @param initialPose starting pose estimate on the field
   */
  public SlipAwarePoseEstimator(
      SwerveDriveKinematics kinematics,
      Rotation2d gyroAngle,
      SwerveModulePosition[] modulePositions,
      Pose2d initialPose) {
    this(kinematics, gyroAngle, modulePositions, initialPose, new Config());
  }

  /**
   * Constructs a {@link SlipAwarePoseEstimator} with explicit tuning parameters. Use this when
   * testing custom estimator noise or outlier-gating settings outside {@code SwerveChassis}.
   *
   * @param kinematics drivetrain kinematics
   * @param gyroAngle current gyro angle
   * @param modulePositions current swerve module positions
   * @param initialPose starting pose estimate on the field
   * @param config estimator configuration (copied by value)
   */
  public SlipAwarePoseEstimator(
      SwerveDriveKinematics kinematics,
      Rotation2d gyroAngle,
      SwerveModulePosition[] modulePositions,
      Pose2d initialPose,
      Config config) {
    this.kinematics = Objects.requireNonNull(kinematics, "kinematics");
    this.moduleLocations = kinematics.getModules();
    this.config = new Config(Objects.requireNonNull(config, "config"));
    this.prevGyroAngle = Objects.requireNonNull(gyroAngle, "gyroAngle");
    this.prevModulePositions =
        kinematics.copy(Objects.requireNonNull(modulePositions, "modulePositions"));

    Objects.requireNonNull(initialPose, "initialPose");
    this.poseEstimate = initialPose;
    this.poseX = initialPose.getX();
    this.poseY = initialPose.getY();
    this.poseThetaRad = initialPose.getRotation().getRadians();
    resetStateCovariance();

    this.biasLearner =
        new CameraBiasLearner(
            this.config.get(IntParam.INITIAL_CAMERA_SLOTS),
            this.config.get(DoubleParam.INITIAL_CAMERA_OFFSET_STD_DEV_M),
            this.config.get(DoubleParam.INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD));
  }

  /** Resets the 3x3 pose covariance matrix to the configured initial diagonal prior. */
  private void resetStateCovariance() {
    double posStd = config.get(DoubleParam.INITIAL_POSITION_STD_DEV_M);
    double hdgStd = config.get(DoubleParam.INITIAL_HEADING_STD_DEV_RAD);
    Mat3.setZero(P);
    P[0] = posStd * posStd;
    P[4] = posStd * posStd;
    P[8] = hdgStd * hdgStd;
  }

  /**
   * Updates the estimator using the current WPILib timestamp and wheel/gyro odometry only (no IMU
   * linear acceleration). Use this if no accelerometer is available; encoder-only kinematic slip
   * detection still runs automatically.
   *
   * @param gyroAngle current gyro heading
   * @param modulePositions current swerve module positions
   * @return updated pose estimate
   */
  public Pose2d update(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
    return updateWithTime(
        MathSharedStore.getTimestamp(), gyroAngle, modulePositions, Double.NaN, Double.NaN);
  }

  /**
   * Updates the estimator using the current WPILib timestamp, wheel/gyro odometry, and robot-frame
   * linear acceleration from the IMU. Use this in live loops when gravity-compensated IMU
   * acceleration is available so wheel slip and impacts inflate wheel uncertainty automatically.
   *
   * @param gyroAngle current gyro heading
   * @param modulePositions current swerve module positions
   * @param imuAxMetersPerSecondSquared forward (+X) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @param imuAyMetersPerSecondSquared leftward (+Y) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @return updated pose estimate
   */
  public Pose2d update(
      Rotation2d gyroAngle,
      SwerveModulePosition[] modulePositions,
      double imuAxMetersPerSecondSquared,
      double imuAyMetersPerSecondSquared) {
    return updateWithTime(
        MathSharedStore.getTimestamp(),
        gyroAngle,
        modulePositions,
        imuAxMetersPerSecondSquared,
        imuAyMetersPerSecondSquared);
  }

  /**
   * Updates the estimator at an explicit timestamp without IMU linear acceleration. Use this in
   * deterministic unit tests, log replays, or high-rate odometry threads with custom timestamps.
   *
   * @param currentTimeSeconds current timestamp, in seconds
   * @param gyroAngle current gyro heading
   * @param modulePositions current swerve module positions
   * @return updated pose estimate
   */
  public Pose2d updateWithTime(
      double currentTimeSeconds, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
    return updateWithTime(currentTimeSeconds, gyroAngle, modulePositions, Double.NaN, Double.NaN);
  }

  /**
   * Updates the estimator at an explicit timestamp with wheel/gyro odometry and robot-frame linear
   * acceleration from the IMU. Called each tick by {@code SwerveChassis}; also useful for offline
   * replay tests with simulated timestamps.
   *
   * @param currentTimeSeconds current timestamp, in seconds
   * @param gyroAngle current gyro heading
   * @param modulePositions current swerve module positions
   * @param imuAxMetersPerSecondSquared forward (+X) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @param imuAyMetersPerSecondSquared leftward (+Y) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @return updated pose estimate
   */
  public Pose2d updateWithTime(
      double currentTimeSeconds,
      Rotation2d gyroAngle,
      SwerveModulePosition[] modulePositions,
      double imuAxMetersPerSecondSquared,
      double imuAyMetersPerSecondSquared) {
    return updateWithTime(
        currentTimeSeconds,
        gyroAngle,
        modulePositions,
        imuAxMetersPerSecondSquared,
        imuAyMetersPerSecondSquared,
        0.0,
        0.0);
  }

  /**
   * Updates the estimator at an explicit timestamp with wheel/gyro odometry, robot-frame linear
   * acceleration, and chassis pitch/roll angles for tilt-aware ramp/bump de-weighting. Called each
   * tick by {@code SwerveChassis}; use this directly in offline replays that include tilt data.
   *
   * @param currentTimeSeconds current timestamp, in seconds
   * @param gyroAngle current gyro heading
   * @param modulePositions current swerve module positions
   * @param imuAxMetersPerSecondSquared forward (+X) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @param imuAyMetersPerSecondSquared leftward (+Y) gravity-compensated IMU acceleration in {@code
   *     m/s^2}, or {@link Double#NaN} when unavailable
   * @param pitchDegrees chassis pitch angle from the IMU, in degrees
   * @param rollDegrees chassis roll angle from the IMU, in degrees
   * @return updated pose estimate
   */
  public Pose2d updateWithTime(
      double currentTimeSeconds,
      Rotation2d gyroAngle,
      SwerveModulePosition[] modulePositions,
      double imuAxMetersPerSecondSquared,
      double imuAyMetersPerSecondSquared,
      double pitchDegrees,
      double rollDegrees) {
    Objects.requireNonNull(gyroAngle, "gyroAngle");
    Objects.requireNonNull(modulePositions, "modulePositions");

    double timestampSec = clampMonotonicTimestamp(currentTimeSeconds);
    double safeDt = advanceClockAndComputeDt(timestampSec);

    Twist2d rawTwist = kinematics.toTwist2d(prevModulePositions, modulePositions);
    double dtheta = gyroAngle.minus(prevGyroAngle).getRadians();
    double rawKinSlipMps =
        PoseFilterMath.computeKinematicWheelResidualMps(
            moduleLocations, prevModulePositions, modulePositions, rawTwist, dtheta, safeDt);
    double rawOmegaSlip = Math.abs(rawTwist.dtheta - dtheta) / safeDt;

    prevModulePositions = kinematics.copy(modulePositions);
    prevGyroAngle = gyroAngle;

    slipDetector.step(
        config,
        rawTwist,
        dtheta,
        rawKinSlipMps,
        rawOmegaSlip,
        imuAxMetersPerSecondSquared,
        imuAyMetersPerSecondSquared,
        safeDt,
        stepQBody,
        slipStepOut);
    applyTiltDeweighting(pitchDegrees, rollDegrees);
    applyDisabledNoiseInflation();

    propagateLivePose(dtheta);
    recordSnapshot(timestampSec, slipStepOut.fusedDx, slipStepOut.fusedDy, dtheta, dtheta / safeDt);
    poseEstimate = new Pose2d(poseX, poseY, new Rotation2d(poseThetaRad));
    return poseEstimate;
  }

  /** Scales planar twist translation and inflates planar process noise when chassis is tilted. */
  private void applyTiltDeweighting(double pitchDegrees, double rollDegrees) {
    double tiltDeg = TiltMath.totalTiltDegrees(pitchDegrees, rollDegrees);
    Config.Values snap = config.snapshot();
    double startDeg = snap.doubles[DoubleParam.TILT_DEWEIGHT_START_DEG.ordinal()];
    double maxDeg = snap.doubles[DoubleParam.TILT_DEWEIGHT_MAX_DEG.ordinal()];
    double scale = TiltMath.translationScale(tiltDeg, startDeg, maxDeg);
    if (scale < 1.0) {
      slipStepOut.fusedDx *= scale;
      slipStepOut.fusedDy *= scale;
      double noiseScale =
          TiltMath.noiseInflationFactor(
              tiltDeg,
              startDeg,
              maxDeg,
              snap.doubles[DoubleParam.TILT_MAX_NOISE_MULTIPLIER.ordinal()]);
      double varScale = noiseScale * noiseScale;
      stepQBody[0] *= varScale;
      stepQBody[1] *= varScale;
      stepQBody[3] *= varScale;
      stepQBody[4] *= varScale;
    }
  }

  /** Inflates odometry process noise while disabled so vision snaps the starting-line pose. */
  private void applyDisabledNoiseInflation() {
    double mult = config.get(DoubleParam.DISABLED_ODOMETRY_NOISE_MULTIPLIER);
    if (!disabled || mult <= 1.0) {
      return;
    }
    double varScale = mult * mult;
    for (int i = 0; i < 9; i++) {
      stepQBody[i] *= varScale;
    }
  }

  /**
   * Notifies the estimator whether the robot is currently disabled so odometry trust can be
   * loosened on the starting line for faster vision convergence. Called automatically each loop by
   * {@code SwerveChassis}; call directly only in standalone estimator tests or replays.
   *
   * @param disabled {@code true} while the robot is disabled
   */
  public void setDisabled(boolean disabled) {
    this.disabled = disabled;
  }

  /**
   * Returns whether disabled-mode odometry noise inflation is currently active. Use this in
   * diagnostics or unit tests verifying disabled pose convergence.
   *
   * @return {@code true} when disabled mode is active
   */
  public boolean isDisabled() {
    return disabled;
  }

  /**
   * Propagates the live scalar pose and covariance across {@code slipStepOut} and {@code dtheta}.
   */
  private void propagateLivePose(double dtheta) {
    propagator.propagate(
        poseX,
        poseY,
        poseThetaRad,
        P,
        slipStepOut.fusedDx,
        slipStepOut.fusedDy,
        dtheta,
        stepQBody,
        scratchPose,
        P);
    poseX = scratchPose[0];
    poseY = scratchPose[1];
    poseThetaRad = scratchPose[2];
  }

  /**
   * Clamps {@code currentTimeSeconds} to be non-decreasing against the latest buffered snapshot.
   */
  private double clampMonotonicTimestamp(double currentTimeSeconds) {
    if (!history.isEmpty()) {
      double latestTs = history.latest().timestampSec;
      if (currentTimeSeconds < latestTs) {
        return latestTs;
      }
    }
    return currentTimeSeconds;
  }

  /** Updates {@code lastUpdateTimestampSec} and returns a bounded step duration in seconds. */
  private double advanceClockAndComputeDt(double timestampSec) {
    double rawDt =
        Double.isFinite(lastUpdateTimestampSec)
            ? (timestampSec - lastUpdateTimestampSec)
            : kNominalDtSeconds;
    lastUpdateTimestampSec = timestampSec;
    return (rawDt > 0.0 && rawDt < kMaxPlausibleDtSeconds)
        ? Math.max(rawDt, kMinDtSeconds)
        : kNominalDtSeconds;
  }

  /** Appends the current live pose, covariance, twist, and process noise to history and trims. */
  private void recordSnapshot(
      double timestampSec, double fusedDx, double fusedDy, double dtheta, double omega) {
    PoseHistory.Snapshot snap = history.push();
    snap.timestampSec = timestampSec;
    snap.x = poseX;
    snap.y = poseY;
    snap.thetaRad = poseThetaRad;
    Mat3.copy(P, snap.P);
    snap.twistDx = fusedDx;
    snap.twistDy = fusedDy;
    snap.twistDtheta = dtheta;
    snap.omegaRadPerSec = omega;
    Mat3.copy(stepQBody, snap.QBody);
    history.trimExpired(timestampSec, config.get(DoubleParam.HISTORY_WINDOW_SECONDS));
  }

  /**
   * Fuses a latency-compensated AprilTag vision measurement into the estimator, replaying all newer
   * odometry steps and vision measurements when the frame arrives out of order. Called
   * automatically by {@code OverVision} through {@code SwerveChassis.addVisionMeasurement}.
   *
   * @param measurement the vision measurement to fuse
   * @return {@code true} if the measurement passed gating and was fused; {@code false} if dropped
   */
  public boolean addVisionMeasurement(VisionMeasurement measurement) {
    Objects.requireNonNull(measurement, "measurement");
    double ts = measurement.timestampSeconds();
    if (measurement.tagCount() <= 0
        || history.isEmpty()
        || !Double.isFinite(ts)
        || ts < history.oldest().timestampSec) {
      rejectedVisionCount++;
      return false;
    }

    int idx = history.findFirstAtOrAfter(ts);
    PoseHistory.Snapshot target = history.at(idx);
    if (!visionFusion.fuseIntoSnapshot(target, measurement, true, config, biasLearner)) {
      rejectedVisionCount++;
      return false;
    }
    target.addVision(measurement);
    acceptedVisionCount++;

    replayHistoryAfter(idx);
    syncLivePoseFromLatest();
    return true;
  }

  /**
   * Replays stored odometry twists and vision frames for all snapshots strictly newer than {@code
   * idx}.
   */
  private void replayHistoryAfter(int idx) {
    for (int k = idx + 1; k < history.size(); k++) {
      PoseHistory.Snapshot prev = history.at(k - 1);
      PoseHistory.Snapshot cur = history.at(k);
      propagator.propagateSnapshot(prev, cur);
      for (int v = 0; v < cur.appliedVisionCount; v++) {
        visionFusion.fuseIntoSnapshot(cur, cur.appliedVision[v], false, config, biasLearner);
      }
    }
  }

  /** Copies the newest historical snapshot back into the live scalar pose and covariance fields. */
  private void syncLivePoseFromLatest() {
    PoseHistory.Snapshot latest = history.latest();
    poseX = latest.x;
    poseY = latest.y;
    poseThetaRad = latest.thetaRad;
    Mat3.copy(latest.P, P);
    poseEstimate = new Pose2d(poseX, poseY, new Rotation2d(poseThetaRad));
  }

  /**
   * Resets the robot's position, gyro baseline, module baseline, and history buffer while keeping
   * learned camera mounting offsets intact. Use this at the start of autonomous or when placing the
   * robot at a known field pose.
   *
   * @param gyroAngle current gyro angle
   * @param modulePositions current swerve module positions
   * @param pose known robot pose on the field
   */
  public void resetPosition(
      Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d pose) {
    this.prevGyroAngle = Objects.requireNonNull(gyroAngle, "gyroAngle");
    this.prevModulePositions =
        kinematics.copy(Objects.requireNonNull(modulePositions, "modulePositions"));
    setPoseInternal(Objects.requireNonNull(pose, "pose"));
  }

  /**
   * Resets the robot's pose and history buffer while keeping the existing gyro and module baselines
   * and learned camera offsets. Use this when updating the estimated pose without re-reading raw
   * wheel encoders.
   *
   * @param pose known robot pose on the field
   */
  public void resetPose(Pose2d pose) {
    setPoseInternal(Objects.requireNonNull(pose, "pose"));
  }

  /** Seeds a zero-twist anchor snapshot after a reset once odometry timestamps have begun. */
  private void seedPostResetSnapshotIfStarted() {
    if (!Double.isFinite(lastUpdateTimestampSec)) {
      return;
    }
    PoseHistory.Snapshot snap = history.push();
    snap.timestampSec = lastUpdateTimestampSec;
    snap.x = poseX;
    snap.y = poseY;
    snap.thetaRad = poseThetaRad;
    Mat3.copy(P, snap.P);
    snap.twistDx = 0.0;
    snap.twistDy = 0.0;
    snap.twistDtheta = 0.0;
    snap.omegaRadPerSec = 0.0;
    Mat3.setZero(snap.QBody);
  }

  /** Resets live pose, covariance, history, slip filters, and Euclidean gate counters. */
  private void setPoseInternal(Pose2d pose) {
    this.poseEstimate = pose;
    this.poseX = pose.getX();
    this.poseY = pose.getY();
    this.poseThetaRad = pose.getRotation().getRadians();
    resetStateCovariance();
    history.clear();
    seedPostResetSnapshotIfStarted();
    slipDetector.reset();
    visionFusion.resetGateCounter();
  }

  /**
   * Resets only the robot's field X/Y translation while keeping its current heading. Use this when
   * touching a known field wall or scoring structure whose position is known but heading should
   * stay untouched.
   *
   * @param translation known field translation, in meters
   */
  public void resetTranslation(Translation2d translation) {
    Objects.requireNonNull(translation, "translation");
    poseX = translation.getX();
    poseY = translation.getY();
    poseEstimate = new Pose2d(poseX, poseY, new Rotation2d(poseThetaRad));
    double posStd = config.get(DoubleParam.INITIAL_POSITION_STD_DEV_M);
    P[0] = posStd * posStd;
    P[4] = posStd * posStd;
    P[1] = 0.0;
    P[2] = 0.0;
    P[3] = 0.0;
    P[5] = 0.0;
    P[6] = 0.0;
    P[7] = 0.0;
    history.clear();
    seedPostResetSnapshotIfStarted();
    visionFusion.resetGateCounter();
  }

  /**
   * Resets only the robot's heading while keeping its current translation and translation
   * covariance. Use this when re-zeroing driver-oriented heading or applying a vision yaw watchdog
   * correction.
   *
   * @param rotation known field heading
   */
  public void resetRotation(Rotation2d rotation) {
    Objects.requireNonNull(rotation, "rotation");
    poseThetaRad = rotation.getRadians();
    poseEstimate = new Pose2d(poseX, poseY, rotation);
    double resetHdg = config.get(DoubleParam.RESET_HEADING_STD_DEV_RAD);
    P[8] = resetHdg * resetHdg;
    P[2] = 0.0;
    P[5] = 0.0;
    P[6] = 0.0;
    P[7] = 0.0;
    history.clear();
    seedPostResetSnapshotIfStarted();
    visionFusion.resetGateCounter();
  }

  /**
   * Zeros all learned per-camera mounting offsets and restores their initial prior covariance. Call
   * this (or toggle {@code CameraOffsets/Reset} on the dashboard) after physically remounting or
   * adjusting a camera bracket.
   */
  public void resetLearnedCameraOffsets() {
    biasLearner.resetAll(config);
  }

  /**
   * Returns the latest fused field pose estimate. Use this whenever robot code needs where the
   * robot currently is on the field.
   *
   * @return estimated robot pose
   */
  public Pose2d getEstimatedPosition() {
    return poseEstimate;
  }

  /**
   * Samples the pose history at a past timestamp, interpolating linearly in SE(2) between
   * neighboring snapshots and clamping to the retained buffer bounds. Use this to align delayed
   * sensor readings (such as game-piece vision or Limelight MegaTag1 yaw checks) with where the
   * robot was at capture time.
   *
   * @param timestampSeconds timestamp to sample at, in seconds
   * @return interpolated pose, or {@link Optional#empty()} if no odometry updates are buffered
   */
  public Optional<Pose2d> sampleAt(double timestampSeconds) {
    return history.sampleAt(timestampSeconds);
  }

  /**
   * Returns a defensive snapshot of the current estimator configuration (including any live
   * dashboard tunable edits). Use this for diagnostics or tests inspecting active filter settings.
   *
   * @return copy of the active configuration
   */
  public Config getConfigSnapshot() {
    return new Config(config);
  }

  /**
   * Returns the learned mounting offset for {@code cameraId}, or {@link CameraOffset#ZERO} if that
   * camera has not yet been allocated. Use this in telemetry or pit checks to see if a camera's
   * measured CAD transform is systematically off by a few centimeters or degrees.
   *
   * @param cameraId camera index assigned in {@code OverVision}
   * @return learned camera offset in robot coordinates
   */
  public CameraOffset getLearnedCameraOffset(int cameraId) {
    return biasLearner.getOffset(cameraId);
  }

  /**
   * Returns the filtered IMU-minus-wheel acceleration residual magnitude in {@code m/s^2}. Use this
   * in telemetry or tuning to verify slip detection sensitivity on a given carpet.
   *
   * @return slip residual magnitude, in {@code m/s^2}
   */
  public double getSlipMagnitudeMetersPerSecondSquared() {
    return slipDetector.getSlipMagnitudeMetersPerSecondSquared();
  }

  /**
   * Returns whether the slip reaction was active on the latest odometry step. Use this for
   * diagnostics or driver telemetry to see when wheelspin or collisions are inflating uncertainty.
   *
   * @return {@code true} while wheel uncertainty is being inflated for slip or impact
   */
  public boolean isSlipping() {
    return slipDetector.isSlipping();
  }

  /**
   * Returns the combined 1-sigma X/Y position uncertainty {@code sqrt(P_xx + P_yy)}, in meters. Use
   * this if a precision auto-align or long-range shot wants to verify pose confidence before
   * firing.
   *
   * @return 1-sigma planar position uncertainty, in meters
   */
  public double getPositionStdDevMeters() {
    return SlipMath.stdDevFromVariance(P[0] + P[4]);
  }

  /**
   * Returns the 1-sigma heading uncertainty {@code sqrt(P_thetatheta)}, in radians. Use this in
   * diagnostics or readiness checks to inspect heading confidence.
   *
   * @return 1-sigma heading uncertainty, in radians
   */
  public double getHeadingStdDevRadians() {
    return SlipMath.stdDevFromVariance(P[8]);
  }

  /**
   * Returns the total number of vision frames fused since startup. Use this in match telemetry or
   * bench checks to confirm cameras are actively feeding pose updates.
   *
   * @return accepted vision frame count
   */
  public long getAcceptedVisionMeasurements() {
    return acceptedVisionCount;
  }

  /**
   * Returns the total number of vision frames rejected or dropped since startup. Use this in
   * telemetry to spot overly aggressive gating or misconfigured camera transforms.
   *
   * @return rejected vision frame count
   */
  public long getRejectedVisionMeasurements() {
    return rejectedVisionCount;
  }

  /* ------------------------------------- ComplexTunable ------------------------------------- */

  /**
   * Returns the WPILib Tunables type identifier for this estimator ({@code
   * "SlipAwarePoseEstimator"}). Called automatically by {@code Tunables.publish(...)}.
   *
   * @return tunable type name
   */
  @Override
  public String getTunableType() {
    return "SlipAwarePoseEstimator";
  }

  /**
   * Publishes core tuning knobs, advanced filter settings, and read-only diagnostic state under
   * {@code table}. Called automatically when {@code SwerveChassis} publishes this estimator to the
   * dashboard.
   *
   * @param table destination tunable table
   */
  @Override
  public void publishTunable(TunableTable table) {
    SlipAwarePoseEstimatorTunables.publish(this, config, table);
  }
}
