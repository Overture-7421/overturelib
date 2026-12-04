// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableTable;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUtil;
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
  private static final double kUntrustedHeadingStdDevRadians = 30.0;
  private static final double kSingleTagHighAmbiguityCutoff = 0.65;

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

    /** Constructs a configuration with simulation-tuned defaults. */
    public Config() {}

    /**
     * Copies another configuration by value and clamps fields into valid ranges.
     *
     * @param other configuration to copy
     */
    public Config(Config other) {
      Objects.requireNonNull(other, "other");
      this.historyWindowSeconds = clampFinite(other.historyWindowSeconds, 0.1, 10.0, 1.5);
      this.initialPositionStdDevMeters =
          clampFinite(other.initialPositionStdDevMeters, 1e-4, 10.0, 0.02);
      this.initialHeadingStdDevRadians =
          clampFinite(other.initialHeadingStdDevRadians, 1e-4, Math.PI, 0.008);
      this.resetHeadingStdDevRadians =
          clampFinite(other.resetHeadingStdDevRadians, 1e-4, Math.PI, 0.005);
      this.initialCameraOffsetStdDevMeters =
          clampFinite(other.initialCameraOffsetStdDevMeters, 1e-4, 0.5, 0.04);
      this.initialCameraYawOffsetStdDevRadians =
          clampFinite(other.initialCameraYawOffsetStdDevRadians, 1e-4, 0.5, 0.035);
      this.initialCameraSlots = MathUtil.clamp(other.initialCameraSlots, 1, 64);

      this.odometryPositionNoiseMeters =
          clampFinite(other.odometryPositionNoiseMeters, 0.0, 0.05, 0.003);
      this.odometryDistanceNoise = clampFinite(other.odometryDistanceNoise, 0.0, 0.2, 0.022);
      this.odometryHeadingNoiseRadians =
          clampFinite(other.odometryHeadingNoiseRadians, 0.0, 0.02, 0.0004);
      this.odometryTurnNoise = clampFinite(other.odometryTurnNoise, 0.0, 0.1, 0.004);

      this.slipReactionThresholdMetersPerSecondSquared =
          clampFinite(other.slipReactionThresholdMetersPerSecondSquared, 0.5, 15.0, 5.5);
      this.slipKinematicThresholdMetersPerSecond =
          clampFinite(other.slipKinematicThresholdMetersPerSecond, 0.05, 5.0, 0.45);
      this.slipGyroOmegaThresholdRadPerSec =
          clampFinite(other.slipGyroOmegaThresholdRadPerSec, 0.1, 10.0, 0.75);
      this.slipAlongGain = clampFinite(other.slipAlongGain, 0.0, 5.0, 1.4);
      this.slipFilterSmoothing = clampFinite(other.slipFilterSmoothing, 0.0, 0.95, 0.72);
      this.slipIsotropicNoiseMeters = clampFinite(other.slipIsotropicNoiseMeters, 0.0, 0.2, 0.012);
      this.slipHeadingNoiseRadians = clampFinite(other.slipHeadingNoiseRadians, 0.0, 0.05, 0.0015);

      this.imuVelocityBlendEnabled = other.imuVelocityBlendEnabled;
      this.imuBlendThresholdMetersPerSecondSquared =
          clampFinite(other.imuBlendThresholdMetersPerSecondSquared, 0.5, 10.0, 3.0);
      this.imuBlendWheelTrustFalloff = clampFinite(other.imuBlendWheelTrustFalloff, 0.0, 5.0, 0.85);
      this.imuBlendMinWheelTrust = clampFinite(other.imuBlendMinWheelTrust, 0.0, 1.0, 0.12);
      this.imuBlendMaxWheelTrust = clampFinite(other.imuBlendMaxWheelTrust, 0.0, 1.0, 0.90);

      this.visionTrustScale = clampFinite(other.visionTrustScale, 0.1, 10.0, 1.0);
      this.maxSingleTagDistanceMeters =
          clampFinite(other.maxSingleTagDistanceMeters, 0.0, 20.0, 0.0);
      this.visionRangeNoiseBaseMeters =
          clampFinite(other.visionRangeNoiseBaseMeters, 0.0, 1.0, 0.025);
      this.visionRangeNoisePerMeterSquared =
          clampFinite(other.visionRangeNoisePerMeterSquared, 0.0, 1.0, 0.015);
      this.visionCrossNoiseBaseMeters =
          clampFinite(other.visionCrossNoiseBaseMeters, 0.0, 1.0, 0.018);
      this.visionCrossNoisePerMeterSquared =
          clampFinite(other.visionCrossNoisePerMeterSquared, 0.0, 1.0, 0.009);
      this.visionHeadingNoiseBaseRadians =
          clampFinite(other.visionHeadingNoiseBaseRadians, 0.0, 1.0, 0.08);
      this.visionHeadingNoisePerMeterSquared =
          clampFinite(other.visionHeadingNoisePerMeterSquared, 0.0, 1.0, 0.025);
      this.visionMinDistanceMeters = clampFinite(other.visionMinDistanceMeters, 0.1, 2.0, 0.4);

      this.maxMahalanobisSquared = clampFinite(other.maxMahalanobisSquared, 5.0, 100.0, 22.0);
      this.positionGateMinMeters = clampFinite(other.positionGateMinMeters, 0.1, 5.0, 0.70);
      this.softMahalanobisSquared = clampFinite(other.softMahalanobisSquared, 1.0, 22.0, 3.24);
      this.softMahalanobisInflation = clampFinite(other.softMahalanobisInflation, 0.0, 5.0, 0.85);
      this.positionGateSigmas = clampFinite(other.positionGateSigmas, 1.0, 10.0, 4.5);
      this.positionGateMarginMeters = clampFinite(other.positionGateMarginMeters, 0.0, 2.0, 0.35);
      this.recoveryConsecutiveRejects = MathUtil.clamp(other.recoveryConsecutiveRejects, 1, 10);
      this.recoveryMaxAmbiguity = clampFinite(other.recoveryMaxAmbiguity, 0.0, 1.0, 0.25);

      this.learnCameraOffsets = other.learnCameraOffsets;
      this.applyCameraOffsets = other.applyCameraOffsets;
      this.cameraOffsetLearningGain = clampFinite(other.cameraOffsetLearningGain, 0.0, 1.0, 0.25);
      this.cameraMaxOffsetMeters = clampFinite(other.cameraMaxOffsetMeters, 0.0, 0.3, 0.09);
      this.cameraMaxYawOffsetRadians = clampFinite(other.cameraMaxYawOffsetRadians, 0.0, 0.3, 0.08);
      this.cameraLearnMaxPositionVarianceMetersSquared =
          clampFinite(other.cameraLearnMaxPositionVarianceMetersSquared, 0.001, 0.1, 0.012);
      this.cameraLearnMaxMahalanobisSquared =
          clampFinite(other.cameraLearnMaxMahalanobisSquared, 0.5, 22.0, 4.5);
      this.cameraLearnMaxAmbiguity = clampFinite(other.cameraLearnMaxAmbiguity, 0.0, 1.0, 0.22);
      this.cameraLearnMaxTurnRateRadiansPerSecond =
          clampFinite(other.cameraLearnMaxTurnRateRadiansPerSecond, 0.1, 10.0, 1.5);
    }

    private static double clampFinite(double v, double min, double max, double fallback) {
      return Double.isFinite(v) ? MathUtil.clamp(v, min, max) : fallback;
    }
  }

  private static final class CameraBiasSlot {
    double bx;
    double by;
    double byaw;
    final double[] P = new double[9];

    void reset(double posStdDev, double yawStdDev) {
      bx = 0.0;
      by = 0.0;
      byaw = 0.0;
      Mat3.setZero(P);
      P[0] = posStdDev * posStdDev;
      P[4] = posStdDev * posStdDev;
      P[8] = yawStdDev * yawStdDev;
    }
  }

  private static final class Snapshot {
    double timestampSec;
    double x;
    double y;
    double thetaRad;
    final double[] P = new double[9];
    double twistDx;
    double twistDy;
    double twistDtheta;
    double omegaRadPerSec;
    final double[] QBody = new double[9];
    VisionMeasurement[] appliedVision = new VisionMeasurement[4];
    int appliedVisionCount;

    void clearVision() {
      Arrays.fill(appliedVision, 0, appliedVisionCount, null);
      appliedVisionCount = 0;
    }

    void addVision(VisionMeasurement meas) {
      if (appliedVisionCount == appliedVision.length) {
        appliedVision = Arrays.copyOf(appliedVision, appliedVision.length * 2);
      }
      appliedVision[appliedVisionCount++] = meas;
    }

    Pose2d toPose2d() {
      return new Pose2d(x, y, new Rotation2d(thetaRad));
    }
  }

  private final SwerveDriveKinematics kinematics;
  private final Config config;

  private SwerveModulePosition[] prevModulePositions;
  private Rotation2d prevGyroAngle;
  private double lastUpdateTimestampSec = Double.NaN;

  private double prevWheelVx;
  private double prevWheelVy;
  private boolean wheelVelInitialized;

  private double imuFusedVx;
  private double imuFusedVy;
  private double filtNuAx;
  private double filtNuAy;
  private double filtKinematicSlipMps;
  private double filtOmegaSlipRadPerSec;
  private boolean imuInitialized;
  private double slipMagnitude;
  private boolean slipping;
  private final Translation2d[] moduleLocations;

  private int consecutiveGateRejects;
  private long acceptedVisionCount;
  private long rejectedVisionCount;

  private Pose2d poseEstimate;
  private double poseX;
  private double poseY;
  private double poseThetaRad;
  private final double[] P = new double[9];

  // Power-of-two ring buffer of preallocated snapshots.
  private Snapshot[] history;
  private int historyHead;
  private int historySize;

  // Dynamic per-camera bias estimates, indexed by cameraId.
  private CameraBiasSlot[] cameraBiasSlots;

  // Preallocated scratch matrices so update and vision replay allocate nothing.
  private final double[] stepQBody = new double[9];
  private final double[] measR = new double[9];
  private final double[] measREff = new double[9];
  private final double[] measS = new double[9];
  private final double[] measSInv = new double[9];
  private final double[] measK = new double[9];
  private final double[] scratch1 = new double[9];
  private final double[] scratch2 = new double[9];
  private final double[] scratch3 = new double[9];
  private final double[] biasH3 = new double[9];
  private final double[] biasRB = new double[9];
  private final double[] biasSB = new double[9];
  private final double[] biasSBInv = new double[9];
  private final double[] biasKB = new double[9];

  /**
   * Constructs a {@link SlipAwarePoseEstimator} with default configuration.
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
   * Constructs a {@link SlipAwarePoseEstimator}.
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

    // 256 slots covers >5 seconds at 50 Hz and >1 second at 200 Hz; grows if needed.
    int initialCap = 256;
    this.history = new Snapshot[initialCap];
    for (int i = 0; i < initialCap; i++) {
      this.history[i] = new Snapshot();
    }

    this.cameraBiasSlots = new CameraBiasSlot[this.config.initialCameraSlots];
    for (int i = 0; i < this.cameraBiasSlots.length; i++) {
      this.cameraBiasSlots[i] = new CameraBiasSlot();
      this.cameraBiasSlots[i].reset(
          this.config.initialCameraOffsetStdDevMeters,
          this.config.initialCameraYawOffsetStdDevRadians);
    }
  }

  private void resetStateCovariance() {
    Mat3.setZero(P);
    P[0] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
    P[4] = config.initialPositionStdDevMeters * config.initialPositionStdDevMeters;
    P[8] = config.initialHeadingStdDevRadians * config.initialHeadingStdDevRadians;
  }

  private void clearHistory() {
    int mask = history.length - 1;
    for (int i = 0; i < historySize; i++) {
      history[(historyHead + i) & mask].clearVision();
    }
    historyHead = 0;
    historySize = 0;
  }

  private Snapshot historyAt(int index) {
    return history[(historyHead + index) & (history.length - 1)];
  }

  private Snapshot pushSnapshot() {
    if (historySize == history.length) {
      int oldCap = history.length;
      int newCap = oldCap * 2;
      Snapshot[] expanded = new Snapshot[newCap];
      int mask = oldCap - 1;
      for (int i = 0; i < historySize; i++) {
        expanded[i] = history[(historyHead + i) & mask];
      }
      for (int i = historySize; i < newCap; i++) {
        expanded[i] = new Snapshot();
      }
      history = expanded;
      historyHead = 0;
    }
    int slotIndex = (historyHead + historySize) & (history.length - 1);
    historySize++;
    Snapshot snap = history[slotIndex];
    snap.clearVision();
    return snap;
  }

  private void trimExpiredHistory(double newestTimestampSec) {
    int mask = history.length - 1;
    double minTimestamp = newestTimestampSec - config.historyWindowSeconds;
    while (historySize > 1 && history[historyHead].timestampSec < minTimestamp) {
      history[historyHead].clearVision();
      historyHead = (historyHead + 1) & mask;
      historySize--;
    }
  }

  private CameraBiasSlot ensureCameraSlot(int cameraId) {
    int id = Math.max(0, cameraId);
    if (id >= cameraBiasSlots.length) {
      int oldLen = cameraBiasSlots.length;
      int newLen = Math.max(id + 1, oldLen * 2);
      cameraBiasSlots = Arrays.copyOf(cameraBiasSlots, newLen);
      for (int i = oldLen; i < newLen; i++) {
        cameraBiasSlots[i] = new CameraBiasSlot();
        cameraBiasSlots[i].reset(
            config.initialCameraOffsetStdDevMeters, config.initialCameraYawOffsetStdDevRadians);
      }
    }
    return cameraBiasSlots[id];
  }

  /**
   * Updates the estimator using the current WPILib timestamp and wheel/gyro odometry only (no IMU
   * linear acceleration).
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
   * linear acceleration from the IMU.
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
   * Updates the estimator at an explicit timestamp without IMU linear acceleration.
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
   * acceleration from the IMU.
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
    Objects.requireNonNull(gyroAngle, "gyroAngle");
    Objects.requireNonNull(modulePositions, "modulePositions");

    double timestampSec = currentTimeSeconds;
    if (historySize > 0) {
      double latestHistTs = historyAt(historySize - 1).timestampSec;
      if (timestampSec < latestHistTs) {
        timestampSec = latestHistTs;
      }
    }

    double rawDt =
        Double.isFinite(lastUpdateTimestampSec)
            ? (timestampSec - lastUpdateTimestampSec)
            : kNominalDtSeconds;
    lastUpdateTimestampSec = timestampSec;
    double safeDt =
        (rawDt > 0.0 && rawDt < kMaxPlausibleDtSeconds)
            ? Math.max(rawDt, kMinDtSeconds)
            : kNominalDtSeconds;

    Twist2d rawTwist = kinematics.toTwist2d(prevModulePositions, modulePositions);
    double dtheta = gyroAngle.minus(prevGyroAngle).getRadians();

    // Encoder-only rigid-body consistency residual across the 4 modules + wheel-vs-gyro omega
    // disagreement (detects 1-3 spinning/airborne wheels without requiring IMU acceleration).
    double kinResSqSum = 0.0;
    int modCount =
        Math.min(
            moduleLocations.length, Math.min(prevModulePositions.length, modulePositions.length));
    for (int i = 0; i < modCount; i++) {
      double dd = modulePositions[i].distanceMeters - prevModulePositions[i].distanceMeters;
      Rotation2d ang = modulePositions[i].angle;
      double mx = dd * ang.getCos();
      double my = dd * ang.getSin();
      double px = rawTwist.dx - dtheta * moduleLocations[i].getY();
      double py = rawTwist.dy + dtheta * moduleLocations[i].getX();
      double ex = mx - px;
      double ey = my - py;
      kinResSqSum += ex * ex + ey * ey;
    }
    double rawKinSlipMps = modCount > 0 ? Math.sqrt(kinResSqSum / modCount) / safeDt : 0.0;
    double rawOmegaSlip = Math.abs(rawTwist.dtheta - dtheta) / safeDt;

    prevModulePositions = kinematics.copy(modulePositions);
    prevGyroAngle = gyroAngle;

    double wheelVx = rawTwist.dx / safeDt;
    double wheelVy = rawTwist.dy / safeDt;
    double omega = dtheta / safeDt;

    double wheelAx = 0.0;
    double wheelAy = 0.0;
    if (wheelVelInitialized) {
      wheelAx = (wheelVx - prevWheelVx) / safeDt - omega * wheelVy;
      wheelAy = (wheelVy - prevWheelVy) / safeDt + omega * wheelVx;
    } else {
      wheelVelInitialized = true;
    }
    prevWheelVx = wheelVx;
    prevWheelVy = wheelVy;

    double alpha = config.slipFilterSmoothing;
    double oneMinusAlpha = 1.0 - alpha;
    filtKinematicSlipMps =
        alpha * filtKinematicSlipMps + oneMinusAlpha * Math.min(rawKinSlipMps, 10.0);
    filtOmegaSlipRadPerSec =
        alpha * filtOmegaSlipRadPerSec + oneMinusAlpha * Math.min(rawOmegaSlip, 15.0);

    boolean hasImu =
        Double.isFinite(imuAxMetersPerSecondSquared)
            && Double.isFinite(imuAyMetersPerSecondSquared);
    if (!hasImu) {
      imuInitialized = false;
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
      filtNuAx = 0.0;
      filtNuAy = 0.0;
      slipMagnitude = 0.0;
    } else if (!imuInitialized) {
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
      filtNuAx = 0.0;
      filtNuAy = 0.0;
      slipMagnitude = 0.0;
      imuInitialized = true;
    } else {
      // Bound single-step residual to +/-25 m/s^2 (~2.5 g) so asynchronous CAN sample-boundary
      // quantization spikes cancel symmetrically instead of falsely triggering wheel slip.
      double nuAx = MathUtil.clamp(imuAxMetersPerSecondSquared - wheelAx, -25.0, 25.0);
      double nuAy = MathUtil.clamp(imuAyMetersPerSecondSquared - wheelAy, -25.0, 25.0);
      filtNuAx = alpha * filtNuAx + oneMinusAlpha * nuAx;
      filtNuAy = alpha * filtNuAy + oneMinusAlpha * nuAy;
      slipMagnitude = Math.hypot(filtNuAx, filtNuAy);
    }

    double fusedDx = rawTwist.dx;
    double fusedDy = rawTwist.dy;
    if (!hasImu
        || !config.imuVelocityBlendEnabled
        || slipMagnitude < config.imuBlendThresholdMetersPerSecondSquared) {
      imuFusedVx = wheelVx;
      imuFusedVy = wheelVy;
    } else {
      double imuPredVx = imuFusedVx + (imuAxMetersPerSecondSquared + omega * imuFusedVy) * safeDt;
      double imuPredVy = imuFusedVy + (imuAyMetersPerSecondSquared - omega * imuFusedVx) * safeDt;
      double minTrust = Math.min(config.imuBlendMinWheelTrust, config.imuBlendMaxWheelTrust);
      double maxTrust = Math.max(config.imuBlendMinWheelTrust, config.imuBlendMaxWheelTrust);
      double rawTrust =
          1.0
              / (1.0
                  + config.imuBlendWheelTrustFalloff
                      * (slipMagnitude - config.imuBlendThresholdMetersPerSecondSquared));
      double wheelTrust = MathUtil.clamp(rawTrust, minTrust, maxTrust);
      imuFusedVx = wheelTrust * wheelVx + (1.0 - wheelTrust) * imuPredVx;
      imuFusedVy = wheelTrust * wheelVy + (1.0 - wheelTrust) * imuPredVy;
      fusedDx = imuFusedVx * safeDt;
      fusedDy = imuFusedVy * safeDt;
    }

    double distStep = Math.hypot(fusedDx, fusedDy);
    double posSigma = config.odometryPositionNoiseMeters + config.odometryDistanceNoise * distStep;
    double rotSigma =
        config.odometryHeadingNoiseRadians + config.odometryTurnNoise * Math.abs(dtheta);

    Mat3.setZero(stepQBody);
    stepQBody[0] = posSigma * posSigma;
    stepQBody[4] = posSigma * posSigma;
    stepQBody[8] = rotSigma * rotSigma;

    double imuExcess =
        hasImu
            ? Math.max(0.0, slipMagnitude - config.slipReactionThresholdMetersPerSecondSquared)
            : 0.0;
    double kinExcess =
        Math.max(0.0, filtKinematicSlipMps - config.slipKinematicThresholdMetersPerSecond) * 6.0;
    double omegaExcess =
        Math.max(0.0, filtOmegaSlipRadPerSec - config.slipGyroOmegaThresholdRadPerSec) * 3.0;
    double excess = Math.max(imuExcess, Math.max(kinExcess, omegaExcess));
    slipping = excess > 0.0;
    if (slipping) {
      double isoSigma = config.slipIsotropicNoiseMeters * excess;
      double isoVar = isoSigma * isoSigma;
      double rotExcessSigma = config.slipHeadingNoiseRadians * excess;
      if (imuExcess > 0.0) {
        double scale = safeDt * config.slipAlongGain;
        double sx = filtNuAx * scale;
        double sy = filtNuAy * scale;
        stepQBody[0] += 4.0 * sx * sx;
        stepQBody[1] += 4.0 * sx * sy;
        stepQBody[3] += 4.0 * sy * sx;
        stepQBody[4] += 4.0 * sy * sy;
      }
      stepQBody[0] += isoVar;
      stepQBody[4] += isoVar;
      stepQBody[8] += rotExcessSigma * rotExcessSigma;
    }

    propagateInPlace(poseX, poseY, poseThetaRad, P, fusedDx, fusedDy, dtheta, stepQBody, null);

    Snapshot snap = pushSnapshot();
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

    trimExpiredHistory(timestampSec);

    poseEstimate = new Pose2d(poseX, poseY, new Rotation2d(poseThetaRad));
    return poseEstimate;
  }

  /**
   * Propagates {@code (x, y, theta, cov)} across twist {@code (dx, dy, dtheta)} with body noise
   * {@code qBody}. Writes into {@code dstSnap} when non-null, otherwise updates the live fields.
   */
  private void propagateInPlace(
      double x,
      double y,
      double theta,
      double[] covIn,
      double dx,
      double dy,
      double dtheta,
      double[] qBody,
      Snapshot dstSnap) {
    double s;
    double c;
    if (Math.abs(dtheta) < 1e-9) {
      s = 1.0 - (dtheta * dtheta) / 6.0;
      c = 0.5 * dtheta;
    } else {
      s = Math.sin(dtheta) / dtheta;
      c = (1.0 - Math.cos(dtheta)) / dtheta;
    }
    double dlx = dx * s - dy * c;
    double dly = dx * c + dy * s;

    double cosTheta = Math.cos(theta);
    double sinTheta = Math.sin(theta);
    double dXw = dlx * cosTheta - dly * sinTheta;
    double dYw = dlx * sinTheta + dly * cosTheta;

    double nextX = x + dXw;
    double nextY = y + dYw;
    double nextTheta = MathUtil.angleModulus(theta + dtheta);

    if (dstSnap != null) {
      dstSnap.x = nextX;
      dstSnap.y = nextY;
      dstSnap.thetaRad = nextTheta;
      Mat3.propagateCovariance(covIn, dXw, dYw, cosTheta, sinTheta, qBody, dstSnap.P);
    } else {
      poseX = nextX;
      poseY = nextY;
      poseThetaRad = nextTheta;
      Mat3.propagateCovariance(covIn, dXw, dYw, cosTheta, sinTheta, qBody, P);
    }
  }

  /**
   * Fuses a latency-compensated AprilTag vision measurement into the estimator, replaying all newer
   * odometry steps and vision measurements when the frame arrives out of order.
   *
   * @param measurement the vision measurement to fuse
   * @return {@code true} if the measurement passed gating and was fused; {@code false} if dropped
   */
  public boolean addVisionMeasurement(VisionMeasurement measurement) {
    Objects.requireNonNull(measurement, "measurement");
    if (measurement.tagCount() <= 0 || historySize == 0) {
      rejectedVisionCount++;
      return false;
    }

    double ts = measurement.timestampSeconds();
    if (!Double.isFinite(ts) || ts < historyAt(0).timestampSec) {
      rejectedVisionCount++;
      return false;
    }

    // Binary search for the first snapshot with timestampSec >= ts.
    int lo = 0;
    int hi = historySize - 1;
    int idx = hi;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (historyAt(mid).timestampSec >= ts) {
        idx = mid;
        hi = mid - 1;
      } else {
        lo = mid + 1;
      }
    }

    Snapshot target = historyAt(idx);
    if (!applyVisionToSnapshot(target, measurement, true)) {
      rejectedVisionCount++;
      return false;
    }
    target.addVision(measurement);
    acceptedVisionCount++;

    for (int k = idx + 1; k < historySize; k++) {
      Snapshot prev = historyAt(k - 1);
      Snapshot cur = historyAt(k);
      propagateInPlace(
          prev.x,
          prev.y,
          prev.thetaRad,
          prev.P,
          cur.twistDx,
          cur.twistDy,
          cur.twistDtheta,
          cur.QBody,
          cur);
      for (int v = 0; v < cur.appliedVisionCount; v++) {
        applyVisionToSnapshot(cur, cur.appliedVision[v], false);
      }
    }

    Snapshot latest = historyAt(historySize - 1);
    poseX = latest.x;
    poseY = latest.y;
    poseThetaRad = latest.thetaRad;
    Mat3.copy(latest.P, P);
    poseEstimate = new Pose2d(poseX, poseY, new Rotation2d(poseThetaRad));
    return true;
  }

  private boolean applyVisionToSnapshot(
      Snapshot snap, VisionMeasurement pkt, boolean isInitialFusion) {
    int numTags = pkt.tagCount();
    boolean hasClean3dHeading = pkt.headingTrusted() && numTags >= 2;

    // Reject single-tag PnP frames with extreme ambiguity when unconstrained by gyro.
    if (numTags == 1
        && pkt.yawLatencySeconds() == 0.0
        && pkt.ambiguity() > kSingleTagHighAmbiguityCutoff) {
      return false;
    }

    double theta = snap.thetaRad;
    double cosTheta = Math.cos(theta);
    double sinTheta = Math.sin(theta);

    // Camera field position and unit line-of-sight vector (from tag centroid toward camera/robot).
    double camRelX = pkt.robotToCamera().getX();
    double camRelY = pkt.robotToCamera().getY();
    double camFieldX = snap.x + cosTheta * camRelX - sinTheta * camRelY;
    double camFieldY = snap.y + sinTheta * camRelX + cosTheta * camRelY;

    double urx;
    double ury;
    double geometricDist;
    Translation2d centroid = pkt.tagCentroidField();
    if (centroid != null) {
      double rx = camFieldX - centroid.getX();
      double ry = camFieldY - centroid.getY();
      geometricDist = Math.hypot(rx, ry);
      if (geometricDist > 1e-3) {
        urx = rx / geometricDist;
        ury = ry / geometricDist;
      } else {
        double rayHeading = theta + pkt.robotToCamera().getRotation().getRadians();
        urx = -Math.cos(rayHeading);
        ury = -Math.sin(rayHeading);
      }
    } else {
      geometricDist = pkt.avgTagDistanceMeters();
      double rayHeading = theta + pkt.robotToCamera().getRotation().getRadians();
      urx = -Math.cos(rayHeading);
      ury = -Math.sin(rayHeading);
    }

    double rawDist = pkt.avgTagDistanceMeters() > 0.0 ? pkt.avgTagDistanceMeters() : geometricDist;
    if (numTags == 1
        && config.maxSingleTagDistanceMeters > 0.0
        && rawDist > config.maxSingleTagDistanceMeters) {
      return false;
    }

    double dist = Math.max(config.visionMinDistanceMeters, rawDist);
    double ucx = -ury;
    double ucy = urx;

    CameraBiasSlot cb = ensureCameraSlot(pkt.cameraId());

    // HBias (2x3): maps robot-frame camera bias [bx, by, byaw] to vision pose residual.
    double hb00 = cosTheta;
    double hb01 = -sinTheta;
    double hb02 = hasClean3dHeading ? 0.0 : -dist * ucx;
    double hb10 = sinTheta;
    double hb11 = cosTheta;
    double hb12 = hasClean3dHeading ? 0.0 : -dist * ucy;

    double applyScale = config.applyCameraOffsets ? 1.0 : 0.0;
    double posBiasShiftX = applyScale * (hb00 * cb.bx + hb01 * cb.by + hb02 * cb.byaw);
    double posBiasShiftY = applyScale * (hb10 * cb.bx + hb11 * cb.by + hb12 * cb.byaw);

    Pose2d rawMeas = pkt.pose();
    double rawHeadingRad = rawMeas.getRotation().getRadians();
    double zCorrX = rawMeas.getX() - posBiasShiftX;
    double zCorrY = rawMeas.getY() - posBiasShiftY;
    double zCorrTh =
        hasClean3dHeading
            ? MathUtil.angleModulus(rawHeadingRad - applyScale * cb.byaw)
            : snap.thetaRad;

    double tagFactor = 1.0 / Math.sqrt(Math.max(1, numTags));
    double ambiguityFactor = 1.0 + 2.0 * MathUtil.clamp(pkt.ambiguity(), 0.0, 1.0);
    double combinedTrust = MathUtil.clamp(config.visionTrustScale * pkt.trustScale(), 0.05, 20.0);
    double invTrust = 1.0 / combinedTrust;

    double mt2SpinCrossErr = dist * Math.abs(snap.omegaRadPerSec) * pkt.yawLatencySeconds();
    double distSq = dist * dist;

    double sigmaRange =
        (config.visionRangeNoiseBaseMeters + config.visionRangeNoisePerMeterSquared * distSq)
            * tagFactor
            * ambiguityFactor
            * invTrust;
    double baseCross =
        (config.visionCrossNoiseBaseMeters + config.visionCrossNoisePerMeterSquared * distSq)
            * tagFactor
            * ambiguityFactor
            * invTrust;
    double sigmaCross = Math.hypot(baseCross, mt2SpinCrossErr);
    double sigmaTheta =
        hasClean3dHeading
            ? (config.visionHeadingNoiseBaseRadians
                    + config.visionHeadingNoisePerMeterSquared * distSq)
                * tagFactor
                * ambiguityFactor
                * invTrust
            : kUntrustedHeadingStdDevRadians;

    double varRange = sigmaRange * sigmaRange;
    double varCross = sigmaCross * sigmaCross;

    // HBias * cb.P * HBias^T (2x2), added when camera offsets are applied.
    double hbp00 = 0.0;
    double hbp01 = 0.0;
    double hbp11 = 0.0;
    if (config.applyCameraOffsets) {
      double t00 = hb00 * cb.P[0] + hb01 * cb.P[3] + hb02 * cb.P[6];
      double t01 = hb00 * cb.P[1] + hb01 * cb.P[4] + hb02 * cb.P[7];
      double t02 = hb00 * cb.P[2] + hb01 * cb.P[5] + hb02 * cb.P[8];
      double t10 = hb10 * cb.P[0] + hb11 * cb.P[3] + hb12 * cb.P[6];
      double t11 = hb10 * cb.P[1] + hb11 * cb.P[4] + hb12 * cb.P[7];
      double t12 = hb10 * cb.P[2] + hb11 * cb.P[5] + hb12 * cb.P[8];
      hbp00 = t00 * hb00 + t01 * hb01 + t02 * hb02;
      hbp01 =
          0.5 * ((t00 * hb10 + t01 * hb11 + t02 * hb12) + (t10 * hb00 + t11 * hb01 + t12 * hb02));
      hbp11 = t10 * hb10 + t11 * hb11 + t12 * hb12;
    }

    Mat3.setZero(measR);
    measR[0] = urx * urx * varRange + ucx * ucx * varCross + hbp00;
    double r01 = urx * ury * varRange + ucx * ucy * varCross + hbp01;
    measR[1] = r01;
    measR[3] = r01;
    measR[4] = ury * ury * varRange + ucy * ucy * varCross + hbp11;
    measR[8] = sigmaTheta * sigmaTheta;

    double innov0 = zCorrX - snap.x;
    double innov1 = zCorrY - snap.y;
    double innov2 = MathUtil.angleModulus(zCorrTh - snap.thetaRad);

    double posErrNorm = Math.hypot(innov0, innov1);
    double posUncertStd = Math.sqrt(Math.max(0.0, snap.P[0] + snap.P[4]));
    double posGate =
        Math.max(
            config.positionGateMinMeters,
            config.positionGateSigmas * posUncertStd + config.positionGateMarginMeters);

    if (isInitialFusion && posErrNorm > posGate) {
      consecutiveGateRejects++;
      if (consecutiveGateRejects >= config.recoveryConsecutiveRejects
          && pkt.ambiguity() < config.recoveryMaxAmbiguity) {
        double inflate = posErrNorm * posErrNorm;
        snap.P[0] += inflate;
        snap.P[4] += inflate;
        consecutiveGateRejects = 0;
      } else {
        return false;
      }
    } else if (isInitialFusion) {
      consecutiveGateRejects = 0;
    }

    Mat3.add(snap.P, measR, measS);
    if (!Mat3.invert(measS, measSInv)) {
      return false;
    }

    double sInvInnov0 = measSInv[0] * innov0 + measSInv[1] * innov1 + measSInv[2] * innov2;
    double sInvInnov1 = measSInv[3] * innov0 + measSInv[4] * innov1 + measSInv[5] * innov2;
    double sInvInnov2 = measSInv[6] * innov0 + measSInv[7] * innov1 + measSInv[8] * innov2;
    double mahaSq = innov0 * sInvInnov0 + innov1 * sInvInnov1 + innov2 * sInvInnov2;
    if (!Double.isFinite(mahaSq) || mahaSq > config.maxMahalanobisSquared) {
      return false;
    }

    if (mahaSq > config.softMahalanobisSquared) {
      double scale =
          1.0 + config.softMahalanobisInflation * (mahaSq - config.softMahalanobisSquared);
      Mat3.scale(measR, scale, measREff);
      Mat3.add(snap.P, measREff, measS);
      if (!Mat3.invert(measS, measSInv)) {
        return false;
      }
    } else {
      Mat3.copy(measR, measREff);
    }

    // Online camera mounting offset learning when well-localized and gently moving.
    double posUncertTrace = snap.P[0] + snap.P[4];
    if (isInitialFusion
        && config.learnCameraOffsets
        && posUncertTrace < config.cameraLearnMaxPositionVarianceMetersSquared
        && mahaSq < config.cameraLearnMaxMahalanobisSquared
        && pkt.ambiguity() < config.cameraLearnMaxAmbiguity
        && Math.abs(snap.omegaRadPerSec) < config.cameraLearnMaxTurnRateRadiansPerSecond) {
      updateCameraBias(
          cb, snap, rawMeas, rawHeadingRad, hasClean3dHeading, hb00, hb01, hb02, hb10, hb11, hb12);
    }

    // K = snap.P * S^-1
    Mat3.mult(snap.P, measSInv, measK);
    double dx0 = measK[0] * innov0 + measK[1] * innov1 + measK[2] * innov2;
    double dx1 = measK[3] * innov0 + measK[4] * innov1 + measK[5] * innov2;
    double dx2 = measK[6] * innov0 + measK[7] * innov1 + measK[8] * innov2;

    snap.x += dx0;
    snap.y += dx1;
    snap.thetaRad = MathUtil.angleModulus(snap.thetaRad + dx2);
    Mat3.josephUpdateIdentityH(snap.P, measK, measREff, scratch1, scratch2, scratch3, snap.P);
    return true;
  }

  private void updateCameraBias(
      CameraBiasSlot cb,
      Snapshot snap,
      Pose2d rawMeas,
      double rawHeadingRad,
      boolean hasClean3dHeading,
      double hb00,
      double hb01,
      double hb02,
      double hb10,
      double hb11,
      double hb12) {
    Mat3.setZero(biasH3);
    biasH3[0] = hb00;
    biasH3[1] = hb01;
    biasH3[2] = hb02;
    biasH3[3] = hb10;
    biasH3[4] = hb11;
    biasH3[5] = hb12;
    if (hasClean3dHeading) {
      biasH3[8] = 1.0;
    }

    double rawRes0 = rawMeas.getX() - snap.x;
    double rawRes1 = rawMeas.getY() - snap.y;
    double rawRes2 = hasClean3dHeading ? MathUtil.angleModulus(rawHeadingRad - snap.thetaRad) : 0.0;

    double biasInnov0 = rawRes0 - (biasH3[0] * cb.bx + biasH3[1] * cb.by + biasH3[2] * cb.byaw);
    double biasInnov1 = rawRes1 - (biasH3[3] * cb.bx + biasH3[4] * cb.by + biasH3[5] * cb.byaw);
    double biasInnov2 = rawRes2 - (biasH3[6] * cb.bx + biasH3[7] * cb.by + biasH3[8] * cb.byaw);

    Mat3.add(measR, snap.P, biasRB);
    if (!hasClean3dHeading) {
      biasRB[8] = 1e6;
    }

    // SB = H3 * cb.P * H3^T + RB
    Mat3.mult(biasH3, cb.P, scratch1);
    Mat3.multTransposeB(scratch1, biasH3, scratch2);
    Mat3.add(scratch2, biasRB, biasSB);
    if (!Mat3.invert(biasSB, biasSBInv)) {
      return;
    }

    // KB = cb.P * H3^T * SB^-1
    Mat3.multTransposeB(cb.P, biasH3, scratch1);
    Mat3.mult(scratch1, biasSBInv, biasKB);

    double gain = config.cameraOffsetLearningGain;
    double dbx = gain * (biasKB[0] * biasInnov0 + biasKB[1] * biasInnov1 + biasKB[2] * biasInnov2);
    double dby = gain * (biasKB[3] * biasInnov0 + biasKB[4] * biasInnov1 + biasKB[5] * biasInnov2);
    double dbyaw =
        gain * (biasKB[6] * biasInnov0 + biasKB[7] * biasInnov1 + biasKB[8] * biasInnov2);

    cb.bx =
        MathUtil.clamp(cb.bx + dbx, -config.cameraMaxOffsetMeters, config.cameraMaxOffsetMeters);
    cb.by =
        MathUtil.clamp(cb.by + dby, -config.cameraMaxOffsetMeters, config.cameraMaxOffsetMeters);
    cb.byaw =
        MathUtil.clamp(
            cb.byaw + dbyaw, -config.cameraMaxYawOffsetRadians, config.cameraMaxYawOffsetRadians);

    // cb.P = (I - gain * KB * H3) * cb.P
    Mat3.mult(biasKB, biasH3, scratch1);
    for (int i = 0; i < 9; i++) {
      scratch2[i] = -gain * scratch1[i];
    }
    scratch2[0] += 1.0;
    scratch2[4] += 1.0;
    scratch2[8] += 1.0;
    Mat3.mult(scratch2, cb.P, scratch3);
    // Keep a ~3 mm / ~0.2 deg variance floor so a camera mount bumped mid-match can still adapt.
    cb.P[0] = Math.max(scratch3[0], 1e-5);
    cb.P[4] = Math.max(scratch3[4], 1e-5);
    cb.P[8] = Math.max(scratch3[8], 1e-5);
    double p01 = 0.5 * (scratch3[1] + scratch3[3]);
    double p02 = 0.5 * (scratch3[2] + scratch3[6]);
    double p12 = 0.5 * (scratch3[5] + scratch3[7]);
    cb.P[1] = p01;
    cb.P[3] = p01;
    cb.P[2] = p02;
    cb.P[6] = p02;
    cb.P[5] = p12;
    cb.P[7] = p12;
  }

  /**
   * Resets the robot's position, gyro baseline, module baseline, and history buffer while keeping
   * learned camera mounting offsets intact.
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
   * and learned camera offsets.
   *
   * @param pose known robot pose on the field
   */
  public void resetPose(Pose2d pose) {
    setPoseInternal(Objects.requireNonNull(pose, "pose"));
  }

  private void seedPostResetSnapshotIfStarted() {
    if (!Double.isFinite(lastUpdateTimestampSec)) {
      return;
    }
    Snapshot snap = pushSnapshot();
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

  private void setPoseInternal(Pose2d pose) {
    this.poseEstimate = pose;
    this.poseX = pose.getX();
    this.poseY = pose.getY();
    this.poseThetaRad = pose.getRotation().getRadians();
    resetStateCovariance();
    clearHistory();
    seedPostResetSnapshotIfStarted();
    this.wheelVelInitialized = false;
    this.imuInitialized = false;
    this.filtNuAx = 0.0;
    this.filtNuAy = 0.0;
    this.filtKinematicSlipMps = 0.0;
    this.filtOmegaSlipRadPerSec = 0.0;
    this.slipMagnitude = 0.0;
    this.slipping = false;
    this.consecutiveGateRejects = 0;
  }

  /**
   * Resets only the robot's translation, keeping its current heading.
   *
   * @param translation known field translation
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
    clearHistory();
    seedPostResetSnapshotIfStarted();
    consecutiveGateRejects = 0;
  }

  /**
   * Resets only the robot's rotation, keeping its current translation and translation covariance.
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
    clearHistory();
    seedPostResetSnapshotIfStarted();
    consecutiveGateRejects = 0;
  }

  /** Zeros all learned per-camera mounting offsets and restores their initial prior covariance. */
  public void resetLearnedCameraOffsets() {
    for (CameraBiasSlot slot : cameraBiasSlots) {
      slot.reset(
          config.initialCameraOffsetStdDevMeters, config.initialCameraYawOffsetStdDevRadians);
    }
  }

  /**
   * Returns the latest estimated field pose.
   *
   * @return estimated robot pose
   */
  public Pose2d getEstimatedPosition() {
    return poseEstimate;
  }

  /**
   * Samples the pose history at a past timestamp, interpolating linearly in SE(2) between
   * neighboring snapshots and clamping to the retained buffer bounds.
   *
   * @param timestampSeconds timestamp to sample at, in seconds
   * @return interpolated pose, or {@link Optional#empty()} if no odometry updates are buffered
   */
  public Optional<Pose2d> sampleAt(double timestampSeconds) {
    if (historySize == 0 || !Double.isFinite(timestampSeconds)) {
      return Optional.empty();
    }
    Snapshot first = historyAt(0);
    if (timestampSeconds <= first.timestampSec || historySize == 1) {
      return Optional.of(first.toPose2d());
    }
    Snapshot last = historyAt(historySize - 1);
    if (timestampSeconds >= last.timestampSec) {
      return Optional.of(last.toPose2d());
    }

    int lo = 0;
    int hi = historySize - 1;
    int upperIdx = hi;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (historyAt(mid).timestampSec >= timestampSeconds) {
        upperIdx = mid;
        hi = mid - 1;
      } else {
        lo = mid + 1;
      }
    }
    if (upperIdx == 0) {
      return Optional.of(first.toPose2d());
    }
    Snapshot before = historyAt(upperIdx - 1);
    Snapshot after = historyAt(upperIdx);
    double span = after.timestampSec - before.timestampSec;
    if (span <= 1e-9) {
      return Optional.of(after.toPose2d());
    }
    double t = (timestampSeconds - before.timestampSec) / span;
    return Optional.of(before.toPose2d().interpolate(after.toPose2d(), t));
  }

  /**
   * Returns a defensive snapshot of the current estimator configuration.
   *
   * @return copy of the active configuration
   */
  public Config getConfigSnapshot() {
    return new Config(config);
  }

  /**
   * Returns the learned mounting offset for {@code cameraId}, or {@link CameraOffset#ZERO} if that
   * camera has not yet been allocated.
   *
   * @param cameraId camera index
   * @return learned camera offset in robot coordinates
   */
  public CameraOffset getLearnedCameraOffset(int cameraId) {
    if (cameraId < 0 || cameraId >= cameraBiasSlots.length) {
      return CameraOffset.ZERO;
    }
    CameraBiasSlot slot = cameraBiasSlots[cameraId];
    return new CameraOffset(slot.bx, slot.by, slot.byaw);
  }

  /**
   * Returns the filtered IMU-minus-wheel acceleration residual magnitude, in meters per second
   * squared.
   *
   * @return slip residual magnitude, in {@code m/s^2}
   */
  public double getSlipMagnitudeMetersPerSecondSquared() {
    return slipMagnitude;
  }

  /**
   * Returns whether the slip reaction was active on the latest odometry step.
   *
   * @return {@code true} while wheel uncertainty is being inflated for slip or impact
   */
  public boolean isSlipping() {
    return slipping;
  }

  /**
   * Returns the combined 1-sigma X/Y position uncertainty {@code sqrt(P_xx + P_yy)}, in meters.
   *
   * @return 1-sigma planar position uncertainty, in meters
   */
  public double getPositionStdDevMeters() {
    return Math.sqrt(Math.max(0.0, P[0] + P[4]));
  }

  /**
   * Returns the 1-sigma heading uncertainty {@code sqrt(P_thetatheta)}, in radians.
   *
   * @return 1-sigma heading uncertainty, in radians
   */
  public double getHeadingStdDevRadians() {
    return Math.sqrt(Math.max(0.0, P[8]));
  }

  /**
   * Returns the total number of vision frames fused since startup.
   *
   * @return accepted vision frame count
   */
  public long getAcceptedVisionMeasurements() {
    return acceptedVisionCount;
  }

  /**
   * Returns the total number of vision frames rejected or dropped since startup.
   *
   * @return rejected vision frame count
   */
  public long getRejectedVisionMeasurements() {
    return rejectedVisionCount;
  }

  /* ------------------------------------- ComplexTunable ------------------------------------- */

  @Override
  public String getTunableType() {
    return "SlipAwarePoseEstimator";
  }

  @Override
  public void publishTunable(TunableTable table) {
    TunableConfig settingCfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
    TunableConfig readOnlyCfg = TunableConfig.of(TunableOption.IMMUTABLE, TunableOption.ALWAYS_GET);
    TunableConfig actionCfg = TunableConfig.of(TunableOption.ROBUST, TunableOption.ALWAYS_GET);

    TunableTable adv = table.getTable("Advanced");

    // 1. Odometry (2 core + 2 advanced = 4)
    table.publishDouble(
        "Odometry/PositionNoise",
        () -> config.odometryPositionNoiseMeters,
        v -> {
          if (Double.isFinite(v)) config.odometryPositionNoiseMeters = MathUtil.clamp(v, 0.0, 0.05);
        },
        settingCfg);
    table.publishDouble(
        "Odometry/DistanceNoise",
        () -> config.odometryDistanceNoise,
        v -> {
          if (Double.isFinite(v)) config.odometryDistanceNoise = MathUtil.clamp(v, 0.0, 0.2);
        },
        settingCfg);
    adv.publishDouble(
        "Odometry/HeadingNoise",
        () -> config.odometryHeadingNoiseRadians,
        v -> {
          if (Double.isFinite(v)) config.odometryHeadingNoiseRadians = MathUtil.clamp(v, 0.0, 0.02);
        },
        settingCfg);
    adv.publishDouble(
        "Odometry/TurnNoise",
        () -> config.odometryTurnNoise,
        v -> {
          if (Double.isFinite(v)) config.odometryTurnNoise = MathUtil.clamp(v, 0.0, 0.1);
        },
        settingCfg);

    // 2. Slip (2 core + 3 advanced = 5)
    table.publishDouble(
        "Slip/ReactionThreshold",
        () -> config.slipReactionThresholdMetersPerSecondSquared,
        v -> {
          if (Double.isFinite(v)) {
            config.slipReactionThresholdMetersPerSecondSquared = MathUtil.clamp(v, 0.5, 10.0);
          }
        },
        settingCfg);
    table.publishDouble(
        "Slip/AlongSlipGain",
        () -> config.slipAlongGain,
        v -> {
          if (Double.isFinite(v)) config.slipAlongGain = MathUtil.clamp(v, 0.0, 5.0);
        },
        settingCfg);
    adv.publishDouble(
        "Slip/FilterSmoothing",
        () -> config.slipFilterSmoothing,
        v -> {
          if (Double.isFinite(v)) config.slipFilterSmoothing = MathUtil.clamp(v, 0.0, 0.95);
        },
        settingCfg);
    adv.publishDouble(
        "Slip/IsotropicNoise",
        () -> config.slipIsotropicNoiseMeters,
        v -> {
          if (Double.isFinite(v)) config.slipIsotropicNoiseMeters = MathUtil.clamp(v, 0.0, 0.2);
        },
        settingCfg);
    adv.publishDouble(
        "Slip/HeadingNoise",
        () -> config.slipHeadingNoiseRadians,
        v -> {
          if (Double.isFinite(v)) config.slipHeadingNoiseRadians = MathUtil.clamp(v, 0.0, 0.05);
        },
        settingCfg);

    // 3. ImuBlend (1 core + 4 advanced = 5)
    table.publishBoolean(
        "ImuBlend/Enabled",
        () -> config.imuVelocityBlendEnabled,
        v -> config.imuVelocityBlendEnabled = v,
        settingCfg);
    adv.publishDouble(
        "ImuBlend/Threshold",
        () -> config.imuBlendThresholdMetersPerSecondSquared,
        v -> {
          if (Double.isFinite(v)) {
            config.imuBlendThresholdMetersPerSecondSquared = MathUtil.clamp(v, 0.5, 10.0);
          }
        },
        settingCfg);
    adv.publishDouble(
        "ImuBlend/WheelTrustFalloff",
        () -> config.imuBlendWheelTrustFalloff,
        v -> {
          if (Double.isFinite(v)) config.imuBlendWheelTrustFalloff = MathUtil.clamp(v, 0.0, 5.0);
        },
        settingCfg);
    adv.publishDouble(
        "ImuBlend/MinWheelTrust",
        () -> config.imuBlendMinWheelTrust,
        v -> {
          if (Double.isFinite(v)) config.imuBlendMinWheelTrust = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "ImuBlend/MaxWheelTrust",
        () -> config.imuBlendMaxWheelTrust,
        v -> {
          if (Double.isFinite(v)) config.imuBlendMaxWheelTrust = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);

    // 4. Vision (2 core + 7 advanced = 9)
    table.publishDouble(
        "Vision/TrustScale",
        () -> config.visionTrustScale,
        v -> {
          if (Double.isFinite(v)) config.visionTrustScale = MathUtil.clamp(v, 0.1, 10.0);
        },
        settingCfg);
    table.publishDouble(
        "Vision/MaxSingleTagDistance",
        () -> config.maxSingleTagDistanceMeters,
        v -> {
          if (Double.isFinite(v)) config.maxSingleTagDistanceMeters = MathUtil.clamp(v, 0.0, 20.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/RangeNoiseBase",
        () -> config.visionRangeNoiseBaseMeters,
        v -> {
          if (Double.isFinite(v)) config.visionRangeNoiseBaseMeters = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/RangeNoisePerM2",
        () -> config.visionRangeNoisePerMeterSquared,
        v -> {
          if (Double.isFinite(v))
            config.visionRangeNoisePerMeterSquared = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/CrossNoiseBase",
        () -> config.visionCrossNoiseBaseMeters,
        v -> {
          if (Double.isFinite(v)) config.visionCrossNoiseBaseMeters = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/CrossNoisePerM2",
        () -> config.visionCrossNoisePerMeterSquared,
        v -> {
          if (Double.isFinite(v))
            config.visionCrossNoisePerMeterSquared = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/HeadingNoiseBase",
        () -> config.visionHeadingNoiseBaseRadians,
        v -> {
          if (Double.isFinite(v))
            config.visionHeadingNoiseBaseRadians = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "Vision/HeadingNoisePerM2",
        () -> config.visionHeadingNoisePerMeterSquared,
        v -> {
          if (Double.isFinite(v)) {
            config.visionHeadingNoisePerMeterSquared = MathUtil.clamp(v, 0.0, 1.0);
          }
        },
        settingCfg);
    adv.publishDouble(
        "Vision/MinDistance",
        () -> config.visionMinDistanceMeters,
        v -> {
          if (Double.isFinite(v)) config.visionMinDistanceMeters = MathUtil.clamp(v, 0.1, 2.0);
        },
        settingCfg);

    // 5. Gates (2 core + 6 advanced = 8)
    table.publishDouble(
        "Gates/MaxMahalanobisSq",
        () -> config.maxMahalanobisSquared,
        v -> {
          if (Double.isFinite(v)) config.maxMahalanobisSquared = MathUtil.clamp(v, 5.0, 100.0);
        },
        settingCfg);
    table.publishDouble(
        "Gates/PositionGateMin",
        () -> config.positionGateMinMeters,
        v -> {
          if (Double.isFinite(v)) config.positionGateMinMeters = MathUtil.clamp(v, 0.1, 5.0);
        },
        settingCfg);
    adv.publishDouble(
        "Gates/SoftMahalanobisSq",
        () -> config.softMahalanobisSquared,
        v -> {
          if (Double.isFinite(v)) config.softMahalanobisSquared = MathUtil.clamp(v, 1.0, 22.0);
        },
        settingCfg);
    adv.publishDouble(
        "Gates/SoftInflation",
        () -> config.softMahalanobisInflation,
        v -> {
          if (Double.isFinite(v)) config.softMahalanobisInflation = MathUtil.clamp(v, 0.0, 5.0);
        },
        settingCfg);
    adv.publishDouble(
        "Gates/PositionGateSigmas",
        () -> config.positionGateSigmas,
        v -> {
          if (Double.isFinite(v)) config.positionGateSigmas = MathUtil.clamp(v, 1.0, 10.0);
        },
        settingCfg);
    adv.publishDouble(
        "Gates/PositionGateMargin",
        () -> config.positionGateMarginMeters,
        v -> {
          if (Double.isFinite(v)) config.positionGateMarginMeters = MathUtil.clamp(v, 0.0, 2.0);
        },
        settingCfg);
    adv.publishInt(
        "Gates/RecoveryRejects",
        () -> config.recoveryConsecutiveRejects,
        v -> config.recoveryConsecutiveRejects = MathUtil.clamp(v, 1, 10),
        settingCfg);
    adv.publishDouble(
        "Gates/RecoveryMaxAmbiguity",
        () -> config.recoveryMaxAmbiguity,
        v -> {
          if (Double.isFinite(v)) config.recoveryMaxAmbiguity = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);

    // 6. CameraOffsets (3 core + 7 advanced = 10)
    table.publishBoolean(
        "CameraOffsets/Learn",
        () -> config.learnCameraOffsets,
        v -> config.learnCameraOffsets = v,
        settingCfg);
    table.publishBoolean(
        "CameraOffsets/Apply",
        () -> config.applyCameraOffsets,
        v -> config.applyCameraOffsets = v,
        settingCfg);
    table.publishBoolean(
        "CameraOffsets/Reset",
        () -> false,
        v -> {
          if (v) {
            resetLearnedCameraOffsets();
          }
        },
        actionCfg);
    adv.publishDouble(
        "CameraOffsets/LearningGain",
        () -> config.cameraOffsetLearningGain,
        v -> {
          if (Double.isFinite(v)) config.cameraOffsetLearningGain = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxOffset",
        () -> config.cameraMaxOffsetMeters,
        v -> {
          if (Double.isFinite(v)) config.cameraMaxOffsetMeters = MathUtil.clamp(v, 0.0, 0.3);
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxYawOffset",
        () -> config.cameraMaxYawOffsetRadians,
        v -> {
          if (Double.isFinite(v)) config.cameraMaxYawOffsetRadians = MathUtil.clamp(v, 0.0, 0.3);
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxPositionVariance",
        () -> config.cameraLearnMaxPositionVarianceMetersSquared,
        v -> {
          if (Double.isFinite(v)) {
            config.cameraLearnMaxPositionVarianceMetersSquared = MathUtil.clamp(v, 0.001, 0.1);
          }
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxMahalanobisSq",
        () -> config.cameraLearnMaxMahalanobisSquared,
        v -> {
          if (Double.isFinite(v)) {
            config.cameraLearnMaxMahalanobisSquared = MathUtil.clamp(v, 0.5, 22.0);
          }
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxAmbiguity",
        () -> config.cameraLearnMaxAmbiguity,
        v -> {
          if (Double.isFinite(v)) config.cameraLearnMaxAmbiguity = MathUtil.clamp(v, 0.0, 1.0);
        },
        settingCfg);
    adv.publishDouble(
        "CameraOffsets/MaxTurnRate",
        () -> config.cameraLearnMaxTurnRateRadiansPerSecond,
        v -> {
          if (Double.isFinite(v)) {
            config.cameraLearnMaxTurnRateRadiansPerSecond = MathUtil.clamp(v, 0.1, 10.0);
          }
        },
        settingCfg);

    // 7. Read-only State (4)
    table.publishDouble(
        "State/SlipMagnitude", this::getSlipMagnitudeMetersPerSecondSquared, null, readOnlyCfg);
    table.publishBoolean("State/Slipping", this::isSlipping, null, readOnlyCfg);
    table.publishDouble("State/PositionStdDev", this::getPositionStdDevMeters, null, readOnlyCfg);
    table.publishDouble("State/HeadingStdDev", this::getHeadingStdDevRadians, null, readOnlyCfg);
  }
}
