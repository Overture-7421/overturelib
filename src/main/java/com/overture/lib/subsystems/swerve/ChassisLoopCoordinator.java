// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.HighRateControlLoop.ControlIntent;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.LoopTimer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Preferences;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Package-private loop state machine and sensor/odometry/dynamics coordinator owned by {@link
 * SwerveChassis}.
 */
final class ChassisLoopCoordinator {
  private static final Translation2d kOrigin = new Translation2d();
  private static final String kPersistedGripKey = "OvertureLib/Swerve/EstimatedMu";

  final ChassisProfile profile;
  final DrivetrainIO io;
  final DoubleSupplier clockSeconds;
  final BooleanSupplier enabledSupplier;
  final DrivetrainIO.Inputs ioInputs = new DrivetrainIO.Inputs();
  final SwerveDriveKinematics kinematics;
  final SlipAwarePoseEstimator odometry;
  final DrivetrainDynamics dynamics;
  final EnergyBudget energyBudget;
  final ChassisTelemetry telemetry;
  final LoopTimer loopTimer;
  final CoastPolicy coastPolicy = new CoastPolicy();
  final HighRateControlLoop highRateLoop;
  private final ReentrantLock controlLock = new ReentrantLock();
  private final OdometrySampleFeeder sampleFeeder = new OdometrySampleFeeder();
  private final double minDrivetrainBudgetAmps;
  private final double maxDrivetrainBudgetAmps;
  private boolean appliedNeutralCoast = false;

  private final SwerveModuleState[] lastCommandedStates = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };

  volatile Pose2d latestPose = new Pose2d();
  volatile ChassisSpeeds currentSpeeds = new ChassisSpeeds();
  private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
  volatile ChassisAccels currentAccels = new ChassisAccels();

  private ChassisSpeeds pendingSpeeds = new ChassisSpeeds();
  private ChassisForces pendingForces = ChassisForces.ZERO;
  private boolean pendingXMode = false;
  private Translation2d pendingCenterOfRotation = kOrigin;
  volatile Translation2d activeCenterOfRotation = kOrigin;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);
  private final List<StartPoseAlert> startPoseAlerts = new ArrayList<>(2);
  private volatile HighRateChassisController activeHighRateController = null;
  private volatile InputRecorder inputRecorder = null;

  volatile boolean acceptingVisionMeasurements = true;
  volatile boolean characterizing = false;
  private ChassisState latestChassisState = null;
  private boolean outputsFlushed = true;
  private double lastPeriodicTimestamp;
  private double lastControlStepTimestamp = Double.NaN;
  private int lastOdometrySampleCount = 0;
  private int controlStepsThisLoop = 0;
  private boolean wasEnabled = false;

  /**
   * Constructs the coordinator, performs an initial batched sensor read, initializes odometry,
   * dynamics, energy budget, and optional 100 Hz inner control loop, and restores any persisted
   * carpet grip estimate.
   *
   * @param config complete drivetrain configuration
   * @param io hardware I/O seam
   * @param clockSeconds monotonic clock supplier, in seconds
   * @param enabledSupplier robot-enabled supplier
   * @param startHighRateLoop {@code true} to launch the 100 Hz HAL {@code Notifier}
   */
  ChassisLoopCoordinator(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      boolean startHighRateLoop) {
    this.profile = config.profile;
    this.io = io;
    this.clockSeconds = clockSeconds;
    this.enabledSupplier = enabledSupplier;
    this.lastPeriodicTimestamp = clockSeconds.getAsDouble();
    this.telemetry = new ChassisTelemetry(config.modules(), config.motorTempWarnC);
    this.loopTimer = new LoopTimer("/Swerve/LoopTime");
    this.highRateLoop = new HighRateControlLoop(config.controlLoopHz, this::stepHighRateTick);
    this.kinematics = new SwerveDriveKinematics(profile.moduleLocations());

    io.readInputs(ioInputs);
    Rotation2d initialGyro = Objects.requireNonNullElse(ioInputs.yaw, Rotation2d.kZero);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics,
            initialGyro,
            ioInputs.modulePositions,
            new Pose2d(),
            config.estimatorConfig);
    this.dynamics = createDynamics(config);
    this.minDrivetrainBudgetAmps = config.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = config.maxDrivetrainBudgetAmps;
    this.energyBudget = new EnergyBudget(config.mainBreakerRatingAmps, config.totalCurrentSupplier);
    registerDrivetrainEnergyConsumer(config);
    if (Preferences.containsKey(kPersistedGripKey)) {
      dynamics.setEstimatedMu(Preferences.getDouble(kPersistedGripKey, profile.defaultCoF()));
    }
    if (startHighRateLoop) {
      highRateLoop.start();
    }
  }

  /** Registers the drivetrain as a priority consumer in {@link #energyBudget}. */
  private void registerDrivetrainEnergyConsumer(SwerveChassisConfig config) {
    double nominalPerMotorSupplyA = profile.supplyCurrentLimitAmps();
    energyBudget.registerConsumer(
        "Drivetrain",
        EnergyBudget.kPriorityDrivetrain,
        Math.max(40.0, config.minDrivetrainBudgetAmps),
        Math.max(config.maxDrivetrainBudgetAmps, 4.0 * nominalPerMotorSupplyA),
        totalAmps -> io.setDriveSupplyCurrentLimit(Math.max(15.0, totalAmps / 4.0)));
  }

  /** Creates {@link DrivetrainDynamics} seeded with the initial measured wheel angles. */
  private DrivetrainDynamics createDynamics(SwerveChassisConfig config) {
    Rotation2d[] initAngles = {
      ioInputs.moduleStates[0].angle,
      ioInputs.moduleStates[1].angle,
      ioInputs.moduleStates[2].angle,
      ioInputs.moduleStates[3].angle
    };
    return new DrivetrainDynamics(
        profile,
        kinematics,
        config.batteryVoltageFloorV,
        config.minDrivetrainBudgetAmps,
        config.maxDrivetrainBudgetAmps,
        config.brakeDragKSAmps,
        config.brakeDragKVAmpsPerWheelRps,
        initAngles);
  }

  /**
   * Runs the start-of-tick periodic phase: persists grip on disable, flushes any leftover tick,
   * refreshes sensors, and updates odometry and dynamics observers.
   */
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
      updateCoastState(dt);
    } finally {
      controlLock.unlock();
    }
    for (int i = 0; i < startPoseAlerts.size(); i++) {
      startPoseAlerts.get(i).update();
    }
    loopTimer.mark("Odometry");
    outputsFlushed = false;
  }

  /** Updates disabled-mode odometry trust and persists carpet grip on enabled->disabled edge. */
  private void handleEnableTransition() {
    boolean enabled = enabledSupplier.getAsBoolean();
    if (!enabled) {
      highRateLoop.clearIntent();
    }
    controlLock.lock();
    try {
      odometry.setDisabled(!enabled);
      if (wasEnabled && !enabled) {
        double prev =
            Preferences.containsKey(kPersistedGripKey)
                ? Preferences.getDouble(kPersistedGripKey, Double.NaN)
                : Double.NaN;
        double next = dynamics.finishSessionAndComputePersistedMu(prev);
        if (Double.isFinite(next)) {
          Preferences.setDouble(kPersistedGripKey, next);
        }
      }
      wasEnabled = enabled;
    } finally {
      controlLock.unlock();
    }
  }

  /** Evaluates {@link CoastPolicy} and dispatches async neutral mode on state changes. */
  private void updateCoastState(double dt) {
    boolean enabled = enabledSupplier.getAsBoolean();
    boolean wantCoast =
        coastPolicy.update(
            enabled,
            currentSpeeds.vxMetersPerSecond,
            currentSpeeds.vyMetersPerSecond,
            currentSpeeds.omegaRadiansPerSecond,
            dt);
    if (wantCoast != appliedNeutralCoast) {
      appliedNeutralCoast = wantCoast;
      io.setNeutralCoast(wantCoast);
    }
  }

  /**
   * Runs the end-of-tick flush phase: resolves intents, steps dynamics, dispatches hardware
   * commands, logs telemetry, and clears per-loop intents.
   */
  void flushOutputs() {
    if (outputsFlushed || latestChassisState == null) {
      return;
    }
    int reportedSteps;
    controlLock.lock();
    try {
      double now = latestChassisState.timestampSeconds();
      double stepDt = measureControlStepDt(now, latestChassisState.dtSeconds());
      ChassisState state = new ChassisState(latestPose, currentSpeeds, currentAccels, stepDt, now);
      latestChassisState = state;
      ControlIntent intent = snapshotIntent(now);
      if (!characterizing) {
        if (enabledSupplier.getAsBoolean()) {
          highRateLoop.publishIntent(intent);
        } else {
          highRateLoop.clearIntent();
        }
        dispatchControlStep(state, intent);
        lastControlStepTimestamp = now;
        controlStepsThisLoop++;
      } else {
        highRateLoop.clearIntent();
      }
      reportedSteps = controlStepsThisLoop;
      controlStepsThisLoop = 0;
      loopTimer.mark("Dynamics");
      publishTelemetrySnapshot(state, reportedSteps);
      InputRecorder rec = inputRecorder;
      if (rec != null) {
        rec.recordTick(now, enabledSupplier.getAsBoolean(), ioInputs, latestPose);
      }
    } finally {
      controlLock.unlock();
    }
    loopTimer.mark("Telemetry");
    loopTimer.end();
    clearLoopIntents();
    outputsFlushed = true;
  }

  /**
   * Executes one high-rate inner control tick (invoked by the 100 Hz {@link HighRateControlLoop}
   * {@code Notifier} or directly in unit tests). Drains queued 200/250 Hz odometry samples without
   * issuing a full CAN refresh and steps {@link DrivetrainDynamics} + hardware outputs atomically.
   */
  void stepHighRateTick() {
    if (characterizing || !enabledSupplier.getAsBoolean() || !controlLock.tryLock()) {
      return;
    }
    try {
      double now = clockSeconds.getAsDouble();
      ControlIntent intent = highRateLoop.activeIntentAt(now);
      if (intent == null || !highRateLoop.shouldRunMidTick(now, lastControlStepTimestamp)) {
        return;
      }
      drainMidTickOdometry();
      double stepDt = measureControlStepDt(now, 1.0 / highRateLoop.getRateHz());
      ChassisState state = new ChassisState(latestPose, currentSpeeds, currentAccels, stepDt, now);
      dispatchControlStep(state, intent);
      lastControlStepTimestamp = now;
      controlStepsThisLoop++;
    } finally {
      controlLock.unlock();
    }
  }

  /** Releases internal telemetry alerts, high-rate loop, loop timer, and hardware sampler. */
  void close() {
    highRateLoop.close();
    io.close();
    energyBudget.close();
    for (int i = 0; i < startPoseAlerts.size(); i++) {
      startPoseAlerts.get(i).close();
    }
    startPoseAlerts.clear();
    telemetry.close();
    loopTimer.close();
  }

  /** Registers a {@link StartPoseAlert} to be polled automatically on each periodic tick. */
  StartPoseAlert registerStartPoseAlert(
      java.util.function.Supplier<Pose2d> expectedStartPose,
      double positionToleranceMeters,
      Rotation2d headingTolerance) {
    StartPoseAlert alert =
        new StartPoseAlert(
            () -> latestPose,
            expectedStartPose,
            enabledSupplier,
            positionToleranceMeters,
            headingTolerance);
    startPoseAlerts.add(alert);
    return alert;
  }

  /** Resolves {@code intent}, steps {@link DrivetrainDynamics}, and sends commands to hardware. */
  private void dispatchControlStep(ChassisState state, ControlIntent intent) {
    activeCenterOfRotation = intent.centerOfRotation();
    HighRateChassisController.ControlOutput resolved =
        HighRateControlLoop.resolveStepOutput(state, intent);
    StepResult step =
        dynamics.step(
            resolved.speeds(),
            currentSpeeds,
            activeCenterOfRotation,
            intent.xMode(),
            ioInputs.batteryVoltageV,
            state.dtSeconds(),
            state.timestampSeconds(),
            resolved.forces());
    ModuleCommand[] cmds = step.moduleCommands();
    for (int i = 0; i < 4; i++) {
      lastCommandedStates[i] = cmds[i].targetState();
    }
    io.setModuleCommands(cmds, intent.xMode());
  }

  /** Captures an immutable {@link ControlIntent} snapshot for the 100 Hz inner loop. */
  private ControlIntent snapshotIntent(double now) {
    return new ControlIntent(
        new ChassisSpeeds(
            pendingSpeeds.vxMetersPerSecond,
            pendingSpeeds.vyMetersPerSecond,
            pendingSpeeds.omegaRadiansPerSecond),
        pendingForces,
        pendingXMode,
        pendingCenterOfRotation,
        pendingModifiers.isEmpty() ? List.of() : List.copyOf(pendingModifiers),
        activeHighRateController,
        now + HighRateControlLoop.kIntentTimeoutSeconds);
  }

  /** Publishes all chassis telemetry plus high-rate inner-loop step cadence. */
  private void publishTelemetrySnapshot(ChassisState state, int controlSteps) {
    telemetry.publishAll(
        state.timestampSeconds(),
        latestPose,
        currentSpeeds,
        activeCenterOfRotation,
        dynamics,
        odometry,
        lastOdometrySampleCount,
        appliedNeutralCoast,
        ioInputs,
        lastCommandedStates,
        io);
    Logging.logDouble(
        "/Swerve/LoopTime/ControlStepsPerLoop",
        controlSteps,
        "count",
        Logging.Destination.LOG_ONLY);
  }

  /**
   * Measures elapsed time since the previous control step, falling back on first tick or spikes.
   */
  private double measureControlStepDt(double now, double fallbackDt) {
    if (!Double.isFinite(lastControlStepTimestamp)) {
      return fallbackDt;
    }
    double dt = now - lastControlStepTimestamp;
    return (dt > 1e-4 && dt < 0.25) ? dt : fallbackDt;
  }

  /** Drains buffered 200/250 Hz odometry samples on a 100 Hz mid-tick without CAN refreshAll. */
  private void drainMidTickOdometry() {
    OdometrySample newest = sampleFeeder.drainMidTick(io, odometry);
    if (newest != null) {
      latestPose = odometry.getEstimatedPosition();
      if (newest.moduleStates() != null) {
        currentSpeeds = kinematics.toChassisSpeeds(newest.moduleStates());
      }
      if (Double.isFinite(newest.gyroOmegaRadPerSec())) {
        ioInputs.gyroOmegaRadPerSec = newest.gyroOmegaRadPerSec();
      }
    }
  }

  /** Measures elapsed loop period in seconds, clamping to nominal loop time on spikes. */
  private double measurePeriod() {
    double now = clockSeconds.getAsDouble();
    double dt = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;
    return (dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  /** Updates pose estimator (draining high-rate samples), measured speeds/accels, and observers. */
  private ChassisState updateOdometry(double dt) {
    double now = clockSeconds.getAsDouble();
    Translation2d imuAccel = ioInputs.linearAccelRobot;
    lastOdometrySampleCount = sampleFeeder.feedPeriodic(odometry, ioInputs, now, imuAccel);
    latestPose = odometry.getEstimatedPosition();
    currentSpeeds = kinematics.toChassisSpeeds(ioInputs.moduleStates);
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
    updateEnergyBudget(dt, now);
    return new ChassisState(latestPose, currentSpeeds, currentAccels, dt, now);
  }

  /** Updates {@link EnergyBudget} thermal breaker model and feeds its ceiling into dynamics. */
  private void updateEnergyBudget(double dt, double now) {
    double driveSupplyA = 0.0;
    for (int i = 0; i < 4; i++) {
      driveSupplyA += Math.max(0.0, ioInputs.driveSupplyCurrentsA[i]);
    }
    double combinedBudgetA =
        energyBudget.update(
            dynamics.getBatterySagBudgetA(),
            driveSupplyA,
            minDrivetrainBudgetAmps,
            maxDrivetrainBudgetAmps,
            dt,
            now);
    dynamics.setExternalCurrentBudgetCeilingAmps(combinedBudgetA);
  }

  /**
   * Clears self-expiring per-loop speeds, forces, X-mode request, pivot override, and modifiers.
   */
  private void clearLoopIntents() {
    pendingSpeeds = new ChassisSpeeds();
    pendingForces = ChassisForces.ZERO;
    pendingXMode = false;
    pendingCenterOfRotation = kOrigin;
    pendingModifiers.clear();
  }

  /** Resets the estimated grip back to profile default and clears persisted {@link Preferences}. */
  void resetEstimatedGrip() {
    controlLock.lock();
    try {
      dynamics.resetEstimatedMu();
      Preferences.remove(kPersistedGripKey);
    } finally {
      controlLock.unlock();
    }
  }

  /**
   * Resets the pose estimator to {@code pose} and updates {@code latestPose}.
   *
   * @param pose known field pose
   */
  void resetPose(Pose2d pose) {
    controlLock.lock();
    try {
      odometry.resetPosition(ioInputs.yaw, ioInputs.modulePositions, pose);
      latestPose = odometry.getEstimatedPosition();
    } finally {
      controlLock.unlock();
    }
  }

  /**
   * Resets only the estimated heading to {@code angleDegrees} and updates {@code latestPose}.
   *
   * @param angleDegrees field heading in degrees
   */
  void resetHeading(double angleDegrees) {
    controlLock.lock();
    try {
      odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
      latestPose = odometry.getEstimatedPosition();
    } finally {
      controlLock.unlock();
    }
  }

  /**
   * Fuses {@code measurement} when vision acceptance is enabled and refreshes {@code latestPose}.
   *
   * @param measurement timestamped AprilTag observation
   * @return {@code true} if fused
   */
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

  /**
   * Samples the pose history at {@code timestampSeconds}.
   *
   * @param timestampSeconds query timestamp in seconds
   * @return interpolated pose if history exists
   */
  Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    controlLock.lock();
    try {
      return odometry.sampleAt(timestampSeconds);
    } finally {
      controlLock.unlock();
    }
  }

  /** Installs or clears an active high-rate inner-loop controller callback. */
  void setHighRateController(HighRateChassisController controller) {
    activeHighRateController = controller;
  }

  /** Attaches or detaches an {@link InputRecorder} for deterministic offline log replay. */
  void setInputRecorder(InputRecorder recorder) {
    inputRecorder = recorder;
  }

  /**
   * Records desired robot-relative speeds for this tick only (clearing any external force FF).
   *
   * @param speeds desired robot-relative velocities
   */
  void setTargetSpeeds(ChassisSpeeds speeds) {
    setTargetSpeeds(speeds, ChassisForces.ZERO);
  }

  /**
   * Records desired robot-relative speeds and optional force feedforward for this tick only.
   *
   * @param speeds desired robot-relative velocities
   * @param forces optional robot-relative chassis or per-wheel forces (nullable)
   */
  void setTargetSpeeds(ChassisSpeeds speeds, ChassisForces forces) {
    pendingSpeeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
    pendingForces = forces != null ? forces : ChassisForces.ZERO;
  }

  /** Requests defensive X-mode wheel lock for this tick only. */
  void requestXMode() {
    pendingXMode = true;
  }

  /**
   * Registers a self-expiring {@link SpeedModifier} for this tick.
   *
   * @param modifier speed modifier to apply before dynamics limiting
   */
  void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  /**
   * Sets the off-center pivot point for this tick only.
   *
   * @param centerOfRotationMeters robot-frame pivot point in meters
   */
  void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    pendingCenterOfRotation =
        Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
  }
}
