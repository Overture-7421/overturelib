// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableTable;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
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
   * robot pose. When {@link Config#applyCameraOffsets} is enabled, the estimator subtracts the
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
   * Configuration for {@link SlipAwarePoseEstimator}.
   *
   * <p>All defaults come from Monte Carlo simulation benchmarks and are copied by value when the
   * estimator is constructed.
   */
  public static class Config {
    /* -------------------- Construction / reset settings (not live-tunable) -------------------- */

    /** Duration of snapshot history retained for latency compensation and replay, in seconds. */
    public double historyWindowSeconds = 1.5;

    /** Initial 1-sigma X/Y position uncertainty on startup and full pose reset, in meters. */
    public double initialPositionStdDevMeters = 0.02;

    /** Initial 1-sigma heading uncertainty on startup and full pose reset, in radians. */
    public double initialHeadingStdDevRadians = 0.008;

    /** 1-sigma heading uncertainty applied by {@link #resetRotation(Rotation2d)}, in radians. */
    public double resetHeadingStdDevRadians = 0.005;

    /** Initial 1-sigma prior on each camera's X/Y mounting offset, in meters. */
    public double initialCameraOffsetStdDevMeters = 0.04;

    /** Initial 1-sigma prior on each camera's yaw mounting offset, in radians. */
    public double initialCameraYawOffsetStdDevRadians = 0.035;

    /** Initial number of preallocated camera offset slots (expands automatically if exceeded). */
    public int initialCameraSlots = 8;

    /* ----------------------------------- Odometry noise ----------------------------------- */

    /** Base 1-sigma X/Y wheel odometry noise added every loop, in meters. */
    public double odometryPositionNoiseMeters = 0.003;

    /** Additional 1-sigma X/Y wheel odometry noise per meter driven, dimensionless fraction. */
    public double odometryDistanceNoise = 0.022;

    /** Base 1-sigma gyro heading noise added every loop, in radians. */
    public double odometryHeadingNoiseRadians = 0.0004;

    /** Additional 1-sigma gyro heading noise per radian turned, dimensionless fraction. */
    public double odometryTurnNoise = 0.004;

    /* ----------------------------------- Tilt de-weighting ----------------------------------- */

    /** Combined chassis tilt (pitch/roll) above which planar odometry begins de-weighting, deg. */
    public double tiltDeweightStartDegrees = 4.0;

    /** Combined chassis tilt at which planar wheel translation is fully zeroed, in degrees. */
    public double tiltDeweightMaxDegrees = 25.0;

    /** Maximum 1-sigma odometry position noise multiplier reached at max tilt ({@code >= 1.0}). */
    public double tiltMaxNoiseMultiplier = 4.0;

    /**
     * 1-sigma odometry noise multiplier applied while the robot is disabled so AprilTag vision
     * converges the starting-line pose rapidly ({@code >= 1.0}; default {@code 5.0}).
     */
    public double disabledOdometryNoiseMultiplier = 5.0;

    /* ----------------------------------- Slip detection ----------------------------------- */

    /**
     * Filtered accelerometer-vs-wheel residual magnitude above which wheel uncertainty is inflated,
     * in meters per second squared.
     */
    public double slipReactionThresholdMetersPerSecondSquared = 5.5;

    /**
     * Filtered 4-module rigid-body kinematic velocity mismatch above which encoder-only wheelspin
     * is flagged, in meters per second.
     */
    public double slipKinematicThresholdMetersPerSecond = 0.45;

    /**
     * Filtered wheel-vs-gyro angular velocity mismatch above which asymmetric wheelspin is flagged,
     * in radians per second.
     */
    public double slipGyroOmegaThresholdRadPerSec = 0.75;

    /** Multiplier scaling directional covariance inflation along the detected slip vector. */
    public double slipAlongGain = 1.4;

    /** Low-pass smoothing factor on the IMU-minus-wheel residual in {@code [0, 0.95]}. */
    public double slipFilterSmoothing = 0.72;

    /**
     * Isotropic 1-sigma position noise added per {@code m/s^2} of residual above {@link
     * #slipReactionThresholdMetersPerSecondSquared}, in meters per {@code (m/s^2)}.
     */
    public double slipIsotropicNoiseMeters = 0.012;

    /**
     * 1-sigma heading noise added per {@code m/s^2} of residual above {@link
     * #slipReactionThresholdMetersPerSecondSquared}, in radians per {@code (m/s^2)}.
     */
    public double slipHeadingNoiseRadians = 0.0015;

    /* ------------------------------ Optional IMU velocity blend ------------------------------ */

    /**
     * Whether to blend integrated accelerometer velocity into odometry during detected slip. Off by
     * default because sensor tilt on field bumps can leak gravity into X/Y.
     */
    public boolean imuVelocityBlendEnabled = false;

    /**
     * Residual magnitude above which IMU velocity blending activates when {@link
     * #imuVelocityBlendEnabled} is true, in meters per second squared.
     */
    public double imuBlendThresholdMetersPerSecondSquared = 3.0;

    /** Rate at which wheel velocity weight drops above the blend threshold. */
    public double imuBlendWheelTrustFalloff = 0.85;

    /** Minimum weight given to wheel velocity during severe slip in {@code [0, 1]}. */
    public double imuBlendMinWheelTrust = 0.12;

    /** Maximum weight given to wheel velocity once blending activates in {@code [0, 1]}. */
    public double imuBlendMaxWheelTrust = 0.90;

    /* ----------------------------------- Vision noise ----------------------------------- */

    /**
     * Global vision trust multiplier applied across all cameras ({@code 1.0} = nominal, {@code >
     * 1.0} trusts vision more, {@code < 1.0} trusts vision less).
     */
    public double visionTrustScale = 1.0;

    /**
     * Hard maximum distance for single-tag observations, in meters ({@code 0.0} disables the hard
     * cutoff and relies on the noise model and outlier gates).
     */
    public double maxSingleTagDistanceMeters = 0.0;

    /** Base 1-sigma vision noise along the camera-to-tag line of sight, in meters. */
    public double visionRangeNoiseBaseMeters = 0.025;

    /** Distance-squared coefficient for line-of-sight vision noise, in meters per {@code m^2}. */
    public double visionRangeNoisePerMeterSquared = 0.015;

    /** Base 1-sigma vision noise perpendicular to the line of sight, in meters. */
    public double visionCrossNoiseBaseMeters = 0.018;

    /** Distance-squared coefficient for cross-range vision noise, in meters per {@code m^2}. */
    public double visionCrossNoisePerMeterSquared = 0.009;

    /** Base 1-sigma vision heading noise when 2+ tags provide 3D rotation, in radians. */
    public double visionHeadingNoiseBaseRadians = 0.08;

    /** Distance-squared coefficient for vision heading noise, in radians per {@code m^2}. */
    public double visionHeadingNoisePerMeterSquared = 0.025;

    /** Minimum effective camera-to-tag distance used in noise calculations, in meters. */
    public double visionMinDistanceMeters = 0.4;

    /* ----------------------------------- Outlier gates ----------------------------------- */

    /** Hard Mahalanobis-squared gate above which a vision frame is rejected. */
    public double maxMahalanobisSquared = 22.0;

    /** Minimum innovation distance gate floor, in meters. */
    public double positionGateMinMeters = 0.70;

    /** Mahalanobis-squared threshold above which Huber-like soft noise inflation begins. */
    public double softMahalanobisSquared = 3.24;

    /** Linear slope of measurement covariance inflation above {@link #softMahalanobisSquared}. */
    public double softMahalanobisInflation = 0.85;

    /** Multiplier on current position std-dev in the Euclidean position gate. */
    public double positionGateSigmas = 4.5;

    /** Additive margin on the Euclidean position gate, in meters. */
    public double positionGateMarginMeters = 0.35;

    /**
     * Consecutive clean vision frames rejected by the Euclidean position gate before covariance is
     * inflated to allow post-crash relocalization.
     */
    public int recoveryConsecutiveRejects = 3;

    /** Maximum PnP ambiguity allowed for a rejected frame to count toward crash recovery. */
    public double recoveryMaxAmbiguity = 0.25;

    /* ------------------------------ Online camera offset learning ------------------------------ */

    /** Whether online learning of per-camera mounting offsets is active (false freezes offsets). */
    public boolean learnCameraOffsets = true;

    /** Whether learned per-camera mounting offsets are subtracted from vision measurements. */
    public boolean applyCameraOffsets = true;

    /** Step-size damping factor on Kalman updates to the camera offset state in {@code [0, 1]}. */
    public double cameraOffsetLearningGain = 0.25;

    /** Symmetric clamp on learned camera X and Y offsets, in meters. */
    public double cameraMaxOffsetMeters = 0.09;

    /** Symmetric clamp on learned camera yaw offsets, in radians. */
    public double cameraMaxYawOffsetRadians = 0.08;

    /**
     * Maximum robot position variance trace {@code (P_xx + P_yy)} allowed when updating camera
     * offsets, in {@code m^2}. Ensures offsets are learned only while well localized.
     */
    public double cameraLearnMaxPositionVarianceMetersSquared = 0.012;

    /** Maximum Mahalanobis-squared innovation allowed when updating camera offsets. */
    public double cameraLearnMaxMahalanobisSquared = 4.5;

    /** Maximum PnP ambiguity allowed when updating camera offsets. */
    public double cameraLearnMaxAmbiguity = 0.22;

    /**
     * Maximum robot yaw rate magnitude allowed when updating camera offsets, in radians per second.
     */
    public double cameraLearnMaxTurnRateRadiansPerSecond = 1.5;

    /**
     * Constructs a configuration with simulation-tuned defaults. Use this when customizing pose
     * estimator noise, outlier gates, or camera-offset learning before passing it to {@code
     * SwerveChassisConfig.Builder#estimatorConfig(Config)}.
     */
    public Config() {}

    /**
     * Copies another configuration by value and clamps fields into valid ranges. Used internally to
     * snapshot settings at construction time.
     *
     * @param other configuration to copy
     */
    public Config(Config other) {
      Objects.requireNonNull(other, "other");
      PoseEstimatorConfigCopier.copyInto(other, this);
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
            this.config.initialCameraSlots,
            this.config.initialCameraOffsetStdDevMeters,
            this.config.initialCameraYawOffsetStdDevRadians);
  }

  /** Resets the 3x3 pose covariance matrix to the configured initial diagonal prior. */
  private void resetStateCovariance() {
    Mat3.setZero(P);
    P[0] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
    P[4] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
    P[8] = config.initialHeadingStdDevRadians * config.initialHeadingStdDevRadians;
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
    double scale =
        TiltMath.translationScale(
            tiltDeg, config.tiltDeweightStartDegrees, config.tiltDeweightMaxDegrees);
    if (scale < 1.0) {
      slipStepOut.fusedDx *= scale;
      slipStepOut.fusedDy *= scale;
      double noiseScale =
          TiltMath.noiseInflationFactor(
              tiltDeg,
              config.tiltDeweightStartDegrees,
              config.tiltDeweightMaxDegrees,
              config.tiltMaxNoiseMultiplier);
      double varScale = noiseScale * noiseScale;
      stepQBody[0] *= varScale;
      stepQBody[1] *= varScale;
      stepQBody[3] *= varScale;
      stepQBody[4] *= varScale;
    }
  }

  /** Inflates odometry process noise while disabled so vision snaps the starting-line pose. */
  private void applyDisabledNoiseInflation() {
    if (!disabled || config.disabledOdometryNoiseMultiplier <= 1.0) {
      return;
    }
    double varScale =
        config.disabledOdometryNoiseMultiplier * config.disabledOdometryNoiseMultiplier;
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
    history.trimExpired(timestampSec, config.historyWindowSeconds);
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
    P[0] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
    P[4] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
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
    P[8] = config.resetHeadingStdDevRadians * config.resetHeadingStdDevRadians;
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
