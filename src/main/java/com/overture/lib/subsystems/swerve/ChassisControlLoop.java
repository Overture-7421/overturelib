// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.ChassisIntentBuffer.ControlIntent;
import com.overture.lib.subsystems.swerve.DrivetrainCommand.WheelTarget;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import com.overture.lib.utils.LoopTimer;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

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

  private final ChassisProfile profile;
  private final DrivetrainIO io;
  private final DoubleSupplier clockSeconds;
  private final BooleanSupplier enabledSupplier;
  private final DrivetrainIO.Inputs ioInputs = new DrivetrainIO.Inputs();
  private final SwerveDriveKinematics kinematics;
  private final SlipAwarePoseEstimator odometry;
  private final DrivetrainDynamics dynamics;
  private final ChassisTelemetry telemetry;
  private final LoopTimer loopTimer;
  private final ChassisAuxLifecycle aux;
  private final ChassisIntentBuffer intents;
  private final ReentrantLock controlLock = new ReentrantLock();

  private final List<OdometrySample> midTickScratch = new ArrayList<>(16);
  private final WheelTarget[] wheelTargetScratch = new WheelTarget[4];
  private final SwerveModuleVelocity[] lastCommandedStates = {
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity()
  };

  private volatile Pose2d latestPose = new Pose2d();
  private volatile ChassisVelocities currentSpeeds = new ChassisVelocities();
  private ChassisVelocities lastSpeeds = new ChassisVelocities();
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
    this.profile = config.profile;
    this.io = io;
    this.clockSeconds = clockSeconds;
    this.enabledSupplier = enabledSupplier;
    this.lastPeriodicTimestamp = clockSeconds.getAsDouble();
    this.telemetry = new ChassisTelemetry(config.modules(), config.motorTempWarnC);
    this.loopTimer = new LoopTimer("/Swerve/LoopTime");
    this.intents = new ChassisIntentBuffer(config.controlLoopHz);
    this.kinematics = new SwerveDriveKinematics(profile.moduleLocations());

    io.readInputs(ioInputs);
    Rotation2d initialGyro = Objects.requireNonNullElse(ioInputs.yaw, Rotation2d.ZERO);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics,
            initialGyro,
            ioInputs.modulePositions,
            new Pose2d(),
            config.estimatorConfig);
    this.dynamics =
        ChassisAuxLifecycle.createDynamics(config, profile, kinematics, ioInputs.moduleStates);
    this.aux = new ChassisAuxLifecycle(config, io, profile, teleopSupplier);
    this.aux.restorePersistedGrip(dynamics, profile);
    if (startHighRateLoop) {
      this.aux.startHighRateNotifier(intents.highRateHz(), this::stepHighRateTick);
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
    controlLock.lock();
    try {
      double dt = measurePeriod();
      latestChassisState = updateOdometry(dt);
      aux.updateCoastState(enabledSupplier.getAsBoolean(), currentSpeeds, dt, io);
    } finally {
      controlLock.unlock();
    }
    aux.pollStartPoseAlerts();
    loopTimer.mark("Odometry");
    outputsFlushed = false;
  }

  /** Updates disabled odometry trust, clears expired intents, and persists grip on disable edge. */
  private void handleEnableTransition() {
    boolean enabled = enabledSupplier.getAsBoolean();
    if (!enabled) {
      intents.clearLatest();
    }
    controlLock.lock();
    try {
      odometry.setDisabled(!enabled);
      if (wasEnabled && !enabled) {
        aux.persistGripOnDisable(dynamics);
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
    aux.publishTelemetry(
        telemetry,
        state,
        latestPose,
        currentSpeeds,
        activeCenterOfRotation,
        dynamics,
        odometry,
        lastOdometrySampleCount,
        ioInputs,
        lastCommandedStates,
        io,
        reportedSteps);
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
    StepResult step =
        dynamics.step(
            aux.applyYawRateDamping(
                resolved.speeds(), enabledSupplier.getAsBoolean(), intent, ioInputs, state),
            currentSpeeds,
            activeCenterOfRotation,
            intent.xMode(),
            ioInputs.batteryVoltageV,
            state.dtSeconds(),
            state.timestampSeconds(),
            resolved.forces());
    ChassisAuxLifecycle.copyWheelTargets(
        step.moduleCommands(), wheelTargetScratch, lastCommandedStates);
    io.applyOutput(new DrivetrainCommand.ClosedLoop(wheelTargetScratch, intent.xMode()));
  }

  /** Returns the built-in teleop gyro yaw-rate damper owned by this control loop. */
  YawRateDamper yawRateDamper() {
    return aux.yawRateDamper();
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
    lastOdometrySampleCount = feedPeriodicOdometry(now, imuAccel);
    latestPose = odometry.getEstimatedPosition();
    currentSpeeds = kinematics.toChassisVelocities(ioInputs.moduleStates);
    currentAccels = new ChassisAccels(currentSpeeds, lastSpeeds, dt);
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
    aux.updateEnergyBudget(dynamics, ioInputs.driveSupplyCurrentsA, dt, now);
    return new ChassisState(latestPose, currentSpeeds, currentAccels, dt, now);
  }

  /** Feeds queued high-rate samples plus the loop-time fallback sample chronologically. */
  private int feedPeriodicOdometry(double nowSeconds, Translation2d loopImuAccel) {
    int applied = 0;
    for (int i = 0; i < ioInputs.odometrySamples.size(); i++) {
      if (applySampleIfNew(ioInputs.odometrySamples.get(i))) {
        applied++;
      }
    }
    if (applied == 0 || !SampleTimeMath.isDuplicateOrStale(nowSeconds, lastOdometryTimestampSec)) {
      odometry.updateWithTime(
          nowSeconds,
          ioInputs.yaw,
          ioInputs.modulePositions,
          loopImuAccel.getX(),
          loopImuAccel.getY(),
          ioInputs.pitchDegrees,
          ioInputs.rollDegrees);
      lastOdometryTimestampSec = nowSeconds;
      applied++;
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
    OdometrySample newest = null;
    for (int i = 0; i < midTickScratch.size(); i++) {
      OdometrySample s = midTickScratch.get(i);
      if (applySampleIfNew(s)) {
        midTickSamplesApplied++;
        newest = s;
      }
    }
    if (newest != null) {
      latestPose = odometry.getEstimatedPosition();
      if (newest.moduleStates() != null) {
        currentSpeeds = kinematics.toChassisVelocities(newest.moduleStates());
      }
      if (Double.isFinite(newest.gyroOmegaRadPerSec())) {
        ioInputs.gyroOmegaRadPerSec = newest.gyroOmegaRadPerSec();
      }
    }
  }

  /** Integrates {@code s} into {@link #odometry} when strictly newer than the last sample. */
  private boolean applySampleIfNew(OdometrySample s) {
    if (SampleTimeMath.isDuplicateOrStale(s.timestampSeconds(), lastOdometryTimestampSec)) {
      return false;
    }
    odometry.updateWithTime(
        s.timestampSeconds(),
        s.yaw(),
        s.modulePositions(),
        s.accelXMps2(),
        s.accelYMps2(),
        s.pitchDegrees(),
        s.rollDegrees());
    lastOdometryTimestampSec = s.timestampSeconds();
    return true;
  }

  /** Releases the high-rate notifier, hardware sampler, alerts, telemetry, and loop timer. */
  @Override
  public void close() {
    intents.clearLatest();
    aux.close();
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
    return aux.registerStartPoseAlert(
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
      aux.clearPersistedGrip();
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
    return ChassisAuxLifecycle.copyModulePositions(ioInputs.modulePositions);
  }

  /** Dispatches open-loop drive SysId voltage across {@link DrivetrainIO}. */
  void applyDriveSysIdVoltage(double volts) {
    io.applyOutput(new DrivetrainCommand.DriveSysId(volts));
  }

  /** Dispatches open-loop steer SysId voltage across {@link DrivetrainIO}. */
  void applyTurnSysIdVoltage(double volts) {
    io.applyOutput(new DrivetrainCommand.TurnSysId(volts));
  }

  /** Returns latest estimated field pose. */
  Pose2d getPose() {
    return latestPose;
  }

  /** Returns latest measured robot-relative chassis velocities. */
  ChassisVelocities getSpeeds() {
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

  /** Returns resolved physical chassis profile. */
  ChassisProfile getProfile() {
    return profile;
  }

  /** Returns whether collision detection is currently triggered. */
  boolean isColliding() {
    return dynamics.isColliding(clockSeconds.getAsDouble());
  }

  /** Returns live estimated carpet grip coefficient. */
  double getEstimatedMu() {
    return dynamics.getEstimatedMu();
  }

  /** Returns live estimated battery internal resistance in ohms. */
  double getEstimatedBatteryResistanceOhm() {
    return dynamics.getEstimatedBatteryResistanceOhm();
  }

  /** Returns live drivetrain supply-current budget in amps. */
  double getCurrentBudgetA() {
    return dynamics.getCurrentBudgetA();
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

  /** Installs or clears an active high-rate inner-loop controller callback. */
  void setHighRateController(HighRateChassisController controller) {
    intents.setHighRateController(controller);
  }

  /** Attaches or detaches an {@link InputRecorder}. */
  void setInputRecorder(InputRecorder recorder) {
    inputRecorder = recorder;
  }

  /** Sets desired disabled-mode neutral coast request. */
  void setCoastRequest(CoastRequest request) {
    aux.setCoastRequest(request);
  }

  /** Returns active disabled-mode coast request. */
  CoastRequest getCoastRequest() {
    return aux.getCoastRequest();
  }

  /** Returns whether motors are currently commanded to Coast mode. */
  boolean isCoasting() {
    return aux.isCoasting();
  }

  /** Returns the whole-robot {@link EnergyBudget}. */
  EnergyBudget getEnergyBudget() {
    return aux.getEnergyBudget();
  }

  /** Reports non-drivetrain mechanism supply current draw. */
  void reportCurrentUsage(String subsystemName, double supplyCurrentAmps) {
    aux.reportCurrentUsage(subsystemName, supplyCurrentAmps);
  }

  /** Records desired robot-relative speeds for this tick only (clearing external force FF). */
  void setTargetSpeeds(ChassisVelocities speeds) {
    intents.setTargetSpeeds(speeds, ChassisForces.ZERO);
  }

  /** Records desired robot-relative speeds and optional force feedforward for this tick only. */
  void setTargetSpeeds(ChassisVelocities speeds, ChassisForces forces) {
    intents.setTargetSpeeds(speeds, forces);
  }

  /** Requests defensive X-mode wheel lock for this tick only. */
  void requestXMode() {
    intents.requestXMode();
  }

  /** Registers a self-expiring {@link SpeedModifier} for this tick. */
  void addSpeedModifier(SpeedModifier modifier) {
    intents.addSpeedModifier(modifier);
  }

  /** Sets the off-center pivot point for this tick only. */
  void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    intents.setCenterOfRotation(centerOfRotationMeters);
  }
}
