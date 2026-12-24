// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.ChassisIntentBuffer.ControlIntent;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.ModuleActuatorCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.LoopTimer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Deep package-private control-loop module owning the complete 50 Hz / 100 Hz swerve tick state
 * machine, {@code controlLock} discipline, high-rate {@code Notifier} cadence, chronological
 * odometry sample draining, dynamics stepping, and {@link DrivetrainIO} actuation for {@link
 * SwerveChassis}.
 */
final class ChassisControlLoop implements AutoCloseable {
  /** Default inner swerve control frequency, in Hz. */
  static final double kDefaultHighRateHz = 100.0;

  private static final Translation2d kOrigin = new Translation2d();

  private final DrivetrainIO io;
  private final DoubleSupplier clockSeconds;
  private final BooleanSupplier enabledSupplier;
  private final DrivetrainIO.Inputs ioInputs = new DrivetrainIO.Inputs();
  private final SwerveDriveKinematics kinematics;
  private final SlipAwarePoseEstimator odometry;
  private final DrivetrainDynamics dynamics;
  private final ChassisTelemetry telemetry;
  private final LoopTimer loopTimer;
  private final ChassisMatchPolicy matchPolicy;
  private final YawRateDamper yawRateDamper;
  private final ChassisIntentBuffer intents;
  private final ReentrantLock controlLock = new ReentrantLock();
  private final AtomicBoolean highRateRunning = new AtomicBoolean(false);
  private Notifier highRateNotifier;

  private final List<OdometrySample> midTickScratch = new ArrayList<>(16);
  private final SwerveModule[] modules;
  private final ModuleActuatorCommand[] actuatorScratch = new ModuleActuatorCommand[4];
  private final SwerveModuleState[] lastCommandedStates = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };

  private volatile Pose2d latestPose = new Pose2d();
  private volatile ChassisSpeeds currentSpeeds = new ChassisSpeeds();
  private final ChassisAccelFilter accelFilter = new ChassisAccelFilter();
  private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
  private volatile ChassisAccels currentAccels = new ChassisAccels();
  private volatile Translation2d activeCenterOfRotation = kOrigin;

  private volatile InputRecorder inputRecorder = null;
  private volatile boolean acceptingVisionMeasurements = true;
  private volatile boolean characterizing = false;

  private ChassisState latestChassisState = null;
  private boolean outputsFlushed = true;
  private double lastPeriodicTimestamp;
  private double lastControlStepTimestamp = Double.NaN;
  private double lastOdometryTimestampSec = Double.NaN;
  private int midTickSamplesApplied = 0;
  private int lastOdometrySampleCount = 0;
  private int controlStepsThisLoop = 0;
  private boolean wasEnabled = false;

  /**
   * Constructs the unified control loop, performs an initial batched sensor read, initializes
   * odometry, dynamics, auxiliary lifecycle helpers, and optionally starts the 100 Hz HAL {@code
   * Notifier}.
   */
  ChassisControlLoop(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      BooleanSupplier teleopSupplier,
      boolean startHighRateLoop) {
    this.io = io;
    this.clockSeconds = clockSeconds;
    this.enabledSupplier = enabledSupplier;
    this.lastPeriodicTimestamp = clockSeconds.getAsDouble();
    this.telemetry = new ChassisTelemetry(config.modules(), config.motorTempWarnC);
    this.loopTimer = new LoopTimer("/Swerve/LoopTime");
    this.intents = new ChassisIntentBuffer(config.controlLoopHz);
    this.kinematics = new SwerveDriveKinematics(config.profile.moduleLocations());
    this.modules = SwerveModule.createAll(config.modules());

    io.readInputs(ioInputs);
    SwerveModule.updateAllFromInputs(modules, ioInputs);
    Rotation2d initialGyro = Objects.requireNonNullElse(ioInputs.yaw, Rotation2d.kZero);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics,
            initialGyro,
            ioInputs.modulePositions,
            new Pose2d(),
            config.estimatorConfig);
    this.dynamics = config.createDynamics(kinematics, ioInputs.moduleStates);
    this.yawRateDamper = new YawRateDamper(config.yawRateDampingConfig, teleopSupplier);
    this.matchPolicy = new ChassisMatchPolicy(config, io, config.profile);
    this.matchPolicy.restorePersistedGrip(dynamics, config.profile);
    if (startHighRateLoop) {
      startHighRateNotifier(intents.highRateHz());
    }
  }

  /** Runs start-of-tick periodic sensing, odometry integration, dynamics observation, and coast. */
  void runPeriodic() {
    handleEnableTransition();
    if (!outputsFlushed && latestChassisState != null) {
      flushOutputs();
    }
    loopTimer.begin();
    io.readInputs(ioInputs);
    loopTimer.mark("Sensors");
    double dt;
    controlLock.lock();
    try {
      dt = measurePeriod();
      latestChassisState = updateOdometry(dt);
    } finally {
      controlLock.unlock();
    }
    matchPolicy.updateCoastState(enabledSupplier.getAsBoolean(), currentSpeeds, dt, io);
    matchPolicy.pollStartPoseAlerts();
    loopTimer.mark("Odometry");
    outputsFlushed = false;
  }

  /** Updates disabled odometry trust, clears expired intents, resets damper, and persists grip. */
  private void handleEnableTransition() {
    boolean enabled = enabledSupplier.getAsBoolean();
    if (!enabled) {
      intents.clearLatest();
    }
    controlLock.lock();
    try {
      odometry.setDisabled(!enabled);
      if (!enabled) {
        yawRateDamper.reset();
      }
      if (wasEnabled && !enabled) {
        matchPolicy.persistGripOnDisable(dynamics);
      }
      wasEnabled = enabled;
    } finally {
      controlLock.unlock();
    }
  }

  /** Runs end-of-tick flush: snapshots intent, steps dynamics, dispatches I/O, and logs state. */
  void flushOutputs() {
    if (outputsFlushed || latestChassisState == null) {
      return;
    }
    controlLock.lock();
    try {
      double now = latestChassisState.timestampSeconds();
      double stepDt = measureControlStepDt(now, latestChassisState.dtSeconds());
      ChassisState state = new ChassisState(latestPose, currentSpeeds, currentAccels, stepDt, now);
      latestChassisState = state;
      ControlIntent intent = intents.snapshot(now);
      if (!characterizing) {
        intents.publishLatest(enabledSupplier.getAsBoolean() ? intent : null);
        dispatchControlStep(state, intent);
        lastControlStepTimestamp = now;
        controlStepsThisLoop++;
      } else {
        intents.clearLatest();
      }
      int reportedSteps = controlStepsThisLoop;
      controlStepsThisLoop = 0;
      loopTimer.mark("Dynamics");
      publishTelemetryAndRecord(state, reportedSteps);
    } finally {
      controlLock.unlock();
    }
    loopTimer.mark("Telemetry");
    loopTimer.end();
    intents.clearPending();
    outputsFlushed = true;
  }

  /**
   * Publishes loop telemetry and captures one replay frame when an {@link InputRecorder} is set.
   */
  private void publishTelemetryAndRecord(ChassisState state, int reportedSteps) {
    telemetry.publishAll(
        state.timestampSeconds(),
        latestPose,
        currentSpeeds,
        activeCenterOfRotation,
        dynamics,
        odometry,
        lastOdometrySampleCount,
        matchPolicy.isAppliedNeutralCoast(),
        ioInputs,
        lastCommandedStates,
        io);
    Logging.logDouble(
        "/Swerve/LoopTime/ControlStepsPerLoop",
        reportedSteps,
        "count",
        Logging.Destination.LOG_ONLY);
    yawRateDamper.logTelemetry();
    InputRecorder rec = inputRecorder;
    if (rec != null) {
      rec.recordTick(
          state.timestampSeconds(), enabledSupplier.getAsBoolean(), ioInputs, latestPose);
    }
  }

  /**
   * Executes one high-rate inner control tick (invoked by the 100 Hz {@code Notifier} or directly
   * in deterministic tests), draining buffered odometry and stepping dynamics atomically.
   */
  void stepHighRateTick() {
    if (characterizing || !enabledSupplier.getAsBoolean() || !controlLock.tryLock()) {
      return;
    }
    try {
      double now = clockSeconds.getAsDouble();
      ControlIntent intent = intents.activeIntentAt(now);
      if (intent == null || !intents.shouldRunMidTick(now, lastControlStepTimestamp)) {
        return;
      }
      drainMidTickOdometry();
      double stepDt = measureControlStepDt(now, 1.0 / intents.highRateHz());
      ChassisState state = new ChassisState(latestPose, currentSpeeds, currentAccels, stepDt, now);
      dispatchControlStep(state, intent);
      lastControlStepTimestamp = now;
      controlStepsThisLoop++;
    } finally {
      controlLock.unlock();
    }
  }

  /**
   * Resolves {@code intent}, applies built-in teleop gyro yaw-rate damping when rotation is
   * uncommanded, steps {@link DrivetrainDynamics}, and dispatches {@link DrivetrainIO}.
   */
  private void dispatchControlStep(ChassisState state, ControlIntent intent) {
    activeCenterOfRotation = intent.centerOfRotation();
    HighRateChassisController.ControlOutput resolved =
        ChassisIntentBuffer.resolveStepOutput(state, intent);
    ChassisSpeeds damped =
        yawRateDamper.apply(
            resolved.speeds(),
            state.measuredSpeeds(),
            enabledSupplier.getAsBoolean(),
            intent,
            ioInputs.gyroOmegaRadPerSec,
            state.dtSeconds());
    StepResult step =
        dynamics.step(
            damped,
            currentSpeeds,
            activeCenterOfRotation,
            intent.xMode(),
            ioInputs.batteryVoltageV,
            state.dtSeconds(),
            state.timestampSeconds(),
            resolved.forces());
    io.applyOutput(
        SwerveModule.resolveAllClosedLoop(
            modules, step.moduleCommands(), intent.xMode(), actuatorScratch, lastCommandedStates));
  }

  /** Returns the built-in teleop gyro yaw-rate damper owned by this control loop. */
  YawRateDamper yawRateDamper() {
    return yawRateDamper;
  }

  /** Returns the match-wide policy module (grip persistence, coast, energy, start-pose alerts). */
  ChassisMatchPolicy matchPolicy() {
    return matchPolicy;
  }

  /** Returns the cross-rate intent buffer owned by this control loop. */
  ChassisIntentBuffer intents() {
    return intents;
  }

  /** Returns the vehicle physics module owned by this control loop. */
  DrivetrainDynamics dynamics() {
    return dynamics;
  }

  /** Measures elapsed time since the previous control step with spike fallback. */
  private double measureControlStepDt(double now, double fallbackDt) {
    if (!Double.isFinite(lastControlStepTimestamp)) {
      return fallbackDt;
    }
    double dt = now - lastControlStepTimestamp;
    return (dt > 1e-4 && dt < 0.25) ? dt : fallbackDt;
  }

  /** Measures elapsed periodic loop period with spike fallback. */
  private double measurePeriod() {
    double now = clockSeconds.getAsDouble();
    double dt = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;
    return (dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  /** Updates odometry (with high-rate sample draining), speeds/accels, dynamics, and energy. */
  private ChassisState updateOdometry(double dt) {
    double now = clockSeconds.getAsDouble();
    Translation2d imuAccel = ioInputs.linearAccelRobot;
    SwerveModule.updateAllFromInputs(modules, ioInputs);
    lastOdometrySampleCount = feedPeriodicOdometry(now, imuAccel);
    latestPose = odometry.getEstimatedPosition();
    currentSpeeds = kinematics.toChassisSpeeds(ioInputs.moduleStates);
    currentAccels = accelFilter.update(new ChassisAccels(currentSpeeds, lastSpeeds, dt), dt);
    lastSpeeds = currentSpeeds;

    dynamics.observeSensors(
        ioInputs.moduleStates,
        currentSpeeds,
        currentAccels,
        ioInputs.driveStatorCurrentsA,
        ioInputs.driveSupplyCurrentsA,
        ioInputs.batteryVoltageV,
        ioInputs.gyroOmegaRadPerSec,
        imuAccel,
        dt,
        now);
    matchPolicy.updateEnergyBudget(dynamics, ioInputs.driveSupplyCurrentsA, dt, now);
    return new ChassisState(latestPose, currentSpeeds, currentAccels, dt, now);
  }

  /** Feeds queued high-rate samples, falling back to the loop snapshot only when none arrive. */
  private int feedPeriodicOdometry(double nowSeconds, Translation2d loopImuAccel) {
    SampleTimeMath.FeedResult res =
        SampleTimeMath.feedHighRateSamples(
            odometry,
            ioInputs.odometrySamples,
            lastOdometryTimestampSec,
            loopImuAccel.getX(),
            loopImuAccel.getY());
    lastOdometryTimestampSec = res.lastTimestampSeconds();
    int applied = res.appliedCount();
    if (applied == 0) {
      odometry.updateWithTime(
          nowSeconds,
          ioInputs.yaw,
          ioInputs.modulePositions,
          loopImuAccel.getX(),
          loopImuAccel.getY(),
          ioInputs.pitchDegrees,
          ioInputs.rollDegrees);
      lastOdometryTimestampSec = nowSeconds;
      applied = 1;
    }
    int total = midTickSamplesApplied + applied;
    midTickSamplesApplied = 0;
    return total;
  }

  /** Drains buffered high-rate samples on a 100 Hz mid-tick without performing a full CAN read. */
  private void drainMidTickOdometry() {
    midTickScratch.clear();
    if (io.drainHighRateSamples(midTickScratch) <= 0) {
      return;
    }
    SampleTimeMath.FeedResult res =
        SampleTimeMath.feedHighRateSamples(
            odometry, midTickScratch, lastOdometryTimestampSec, Double.NaN, Double.NaN);
    lastOdometryTimestampSec = res.lastTimestampSeconds();
    midTickSamplesApplied += res.appliedCount();
    OdometrySample newest = res.newestSample();
    if (newest != null) {
      latestPose = odometry.getEstimatedPosition();
      if (newest.moduleStates() != null) {
        currentSpeeds = kinematics.toChassisSpeeds(newest.moduleStates());
        SwerveModule.updateAllFromSample(modules, newest);
      }
      if (Double.isFinite(newest.gyroOmegaRadPerSec())) {
        ioInputs.gyroOmegaRadPerSec = newest.gyroOmegaRadPerSec();
      }
    }
  }

  /**
   * Starts the HAL {@link Notifier} running {@link #stepHighRateTick()} when {@code rateHz > 50}.
   */
  private void startHighRateNotifier(double rateHz) {
    if (rateHz <= 50.0 + 1e-6 || !highRateRunning.compareAndSet(false, true)) {
      return;
    }
    highRateNotifier =
        new Notifier(
            () -> {
              if (highRateRunning.get()) {
                stepHighRateTick();
              }
            });
    highRateNotifier.setName("OvertureSwerveControl100Hz");
    highRateNotifier.startPeriodic(1.0 / rateHz);
  }

  /** Releases the high-rate notifier, hardware sampler, alerts, telemetry, and loop timer. */
  @Override
  public void close() {
    intents.clearLatest();
    highRateRunning.set(false);
    if (highRateNotifier != null) {
      highRateNotifier.stop();
      highRateNotifier.close();
      highRateNotifier = null;
    }
    matchPolicy.close();
    io.close();
    telemetry.close();
    loopTimer.close();
  }

  /** Publishes pose estimator, dodge, and dynamics tunables for {@code chassis}. */
  void publishTunables(SwerveChassis chassis, SwerveDodge.Config dodgeConfig) {
    ChassisTelemetry.publishTunables(chassis, odometry, dodgeConfig);
  }

  /** Builds the drive SysId routine bound to this loop's sensor snapshot. */
  SysIdRoutine createDriveSysIdRoutine(SwerveChassis chassis) {
    return ChassisCommands.createDriveSysIdRoutine(chassis, ioInputs);
  }

  /** Builds the steer SysId routine bound to this loop's sensor snapshot. */
  SysIdRoutine createSteerSysIdRoutine(SwerveChassis chassis) {
    return ChassisCommands.createSteerSysIdRoutine(chassis, ioInputs);
  }

  /** Registers a disabled-mode {@link StartPoseAlert}. */
  StartPoseAlert registerStartPoseAlert(
      Supplier<Pose2d> expectedStartPose,
      double positionToleranceMeters,
      Rotation2d headingTolerance) {
    return matchPolicy.registerStartPoseAlert(
        () -> latestPose,
        expectedStartPose,
        enabledSupplier,
        positionToleranceMeters,
        headingTolerance);
  }

  /** Resets carpet grip estimate to profile default and clears persisted preferences. */
  void resetEstimatedGrip() {
    controlLock.lock();
    try {
      dynamics.resetEstimatedMu();
      matchPolicy.clearPersistedGrip();
    } finally {
      controlLock.unlock();
    }
  }

  /** Resets full pose estimate under {@code controlLock}. */
  void resetPose(Pose2d pose) {
    controlLock.lock();
    try {
      odometry.resetPosition(ioInputs.yaw, ioInputs.modulePositions, pose);
      latestPose = odometry.getEstimatedPosition();
    } finally {
      controlLock.unlock();
    }
  }

  /** Resets heading only under {@code controlLock}. */
  void resetHeading(double angleDegrees) {
    controlLock.lock();
    try {
      odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
      latestPose = odometry.getEstimatedPosition();
    } finally {
      controlLock.unlock();
    }
  }

  /** Fuses a vision observation under {@code controlLock} when vision acceptance is enabled. */
  boolean addVisionMeasurement(VisionMeasurement measurement) {
    if (!acceptingVisionMeasurements) {
      return false;
    }
    InputRecorder rec = inputRecorder;
    if (rec != null) {
      rec.recordVision(measurement);
    }
    controlLock.lock();
    try {
      boolean fused = odometry.addVisionMeasurement(measurement);
      if (fused) {
        latestPose = odometry.getEstimatedPosition();
      }
      return fused;
    } finally {
      controlLock.unlock();
    }
  }

  /** Samples pose history at {@code timestampSeconds} under {@code controlLock}. */
  Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    controlLock.lock();
    try {
      return odometry.sampleAt(timestampSeconds);
    } finally {
      controlLock.unlock();
    }
  }

  /** Returns defensive copy of latest measured swerve module positions. */
  SwerveModulePosition[] getModulePositionsCopy() {
    return DrivetrainCommand.copyModulePositions(ioInputs.modulePositions);
  }

  /** Dispatches open-loop drive SysId voltage across {@link DrivetrainIO}. */
  void applyDriveSysIdVoltage(double volts) {
    io.applyOutput(SwerveModule.resolveAllDriveSysId(modules, volts, actuatorScratch));
  }

  /** Dispatches open-loop steer SysId voltage across {@link DrivetrainIO}. */
  void applyTurnSysIdVoltage(double volts) {
    io.applyOutput(SwerveModule.resolveAllTurnSysId(modules, volts, actuatorScratch));
  }

  /** Returns latest estimated field pose. */
  Pose2d getPose() {
    return latestPose;
  }

  /** Returns latest measured robot-relative chassis velocities. */
  ChassisSpeeds getSpeeds() {
    return currentSpeeds;
  }

  /** Returns latest measured robot-relative chassis accelerations. */
  ChassisAccels getAccels() {
    return currentAccels;
  }

  /** Returns latest active robot-frame center of rotation. */
  Translation2d getCenterOfRotation() {
    return activeCenterOfRotation;
  }

  /** Returns latest raw Pigeon yaw reading. */
  Rotation2d getGyroYaw() {
    return ioInputs.yaw;
  }

  /** Returns latest cached gyro yaw rate in rad/s. */
  double getGyroOmegaRadPerSec() {
    return ioInputs.gyroOmegaRadPerSec;
  }

  /** Returns whether collision detection is currently triggered. */
  boolean isColliding() {
    return dynamics.isColliding(clockSeconds.getAsDouble());
  }

  /** Returns learned mounting offset for {@code cameraId}. */
  SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
    return odometry.getLearnedCameraOffset(cameraId);
  }

  /** Enables or disables vision measurement acceptance. */
  void setAcceptingVisionMeasurements(boolean accepting) {
    acceptingVisionMeasurements = accepting;
  }

  /** Toggles SysId characterization bypass mode. */
  void setCharacterizing(boolean active) {
    characterizing = active;
  }

  /** Attaches or detaches an {@link InputRecorder}. */
  void setInputRecorder(InputRecorder recorder) {
    inputRecorder = recorder;
  }
}
