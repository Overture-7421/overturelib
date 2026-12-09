// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import com.overture.lib.utils.LoopTimer;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.preferences.Preferences;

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
  private final double minDrivetrainBudgetAmps;
  private final double maxDrivetrainBudgetAmps;
  private boolean appliedNeutralCoast = false;

  private final SwerveModuleVelocity[] lastCommandedStates = {
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity()
  };

  Pose2d latestPose = new Pose2d();
  ChassisVelocities currentSpeeds = new ChassisVelocities();
  private ChassisVelocities lastSpeeds = new ChassisVelocities();
  ChassisAccels currentAccels = new ChassisAccels();

  private ChassisVelocities pendingSpeeds = new ChassisVelocities();
  private ChassisForces pendingForces = ChassisForces.ZERO;
  private boolean pendingXMode = false;
  private Translation2d pendingCenterOfRotation = kOrigin;
  Translation2d activeCenterOfRotation = kOrigin;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);

  boolean acceptingVisionMeasurements = true;
  boolean characterizing = false;
  private ChassisState latestChassisState = null;
  private boolean outputsFlushed = true;
  private double lastPeriodicTimestamp;
  private double lastOdometryTimestamp = Double.NaN;
  private int lastOdometrySampleCount = 0;
  private boolean wasEnabled = false;

  /**
   * Constructs the coordinator, performs an initial batched sensor read, initializes odometry and
   * dynamics, and restores any persisted carpet grip estimate.
   *
   * @param config complete drivetrain configuration
   * @param io hardware I/O seam
   * @param clockSeconds monotonic clock supplier, in seconds
   * @param enabledSupplier robot-enabled supplier
   */
  ChassisLoopCoordinator(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    this.profile = config.profile;
    this.io = io;
    this.clockSeconds = clockSeconds;
    this.enabledSupplier = enabledSupplier;
    this.lastPeriodicTimestamp = clockSeconds.getAsDouble();
    this.telemetry = new ChassisTelemetry(config.modules(), config.motorTempWarnC);
    this.loopTimer = new LoopTimer("/Swerve/LoopTime");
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
    this.dynamics = createDynamics(config);
    this.minDrivetrainBudgetAmps = config.minDrivetrainBudgetAmps;
    this.maxDrivetrainBudgetAmps = config.maxDrivetrainBudgetAmps;
    this.energyBudget = new EnergyBudget(config.mainBreakerRatingAmps, config.totalCurrentSupplier);
    double nominalPerMotorSupplyA = profile.supplyCurrentLimitAmps();
    this.energyBudget.registerConsumer(
        "Drivetrain",
        EnergyBudget.kPriorityDrivetrain,
        Math.max(40.0, config.minDrivetrainBudgetAmps),
        Math.max(config.maxDrivetrainBudgetAmps, 4.0 * nominalPerMotorSupplyA),
        totalAmps -> io.setDriveSupplyCurrentLimit(Math.max(15.0, totalAmps / 4.0)));
    if (Preferences.containsKey(kPersistedGripKey)) {
      dynamics.setEstimatedMu(Preferences.getDouble(kPersistedGripKey, profile.defaultCoF()));
    }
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
    double dt = measurePeriod();
    latestChassisState = updateOdometry(dt);
    updateCoastState(dt);
    loopTimer.mark("Odometry");
    outputsFlushed = false;
  }

  /** Updates disabled-mode odometry trust and persists carpet grip on enabled->disabled edge. */
  private void handleEnableTransition() {
    boolean enabled = enabledSupplier.getAsBoolean();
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
  }

  /** Evaluates {@link CoastPolicy} and dispatches async neutral mode on state changes. */
  private void updateCoastState(double dt) {
    boolean enabled = enabledSupplier.getAsBoolean();
    boolean wantCoast =
        coastPolicy.update(enabled, currentSpeeds.vx, currentSpeeds.vy, currentSpeeds.omega, dt);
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
    ChassisState state =
        new ChassisState(
            latestPose,
            latestChassisState.measuredSpeeds(),
            latestChassisState.measuredAccels(),
            latestChassisState.dtSeconds(),
            latestChassisState.timestampSeconds());
    latestChassisState = state;

    if (!characterizing) {
      dispatchDynamicsStep(state);
    }
    loopTimer.mark("Dynamics");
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
    loopTimer.mark("Telemetry");
    loopTimer.end();
    clearLoopIntents();
    outputsFlushed = true;
  }

  /** Releases internal telemetry alerts, loop timer, and hardware sampler resources. */
  void close() {
    io.close();
    energyBudget.close();
    telemetry.close();
    loopTimer.close();
  }

  /** Resolves desired velocity intent, steps {@link DrivetrainDynamics}, and sends commands. */
  private void dispatchDynamicsStep(ChassisState state) {
    ChassisVelocities desired = resolveIntent(state);
    StepResult step =
        dynamics.step(
            desired,
            currentSpeeds,
            activeCenterOfRotation,
            pendingXMode,
            ioInputs.batteryVoltageV,
            state.dtSeconds(),
            state.timestampSeconds(),
            pendingForces);
    ModuleCommand[] cmds = step.moduleCommands();
    for (int i = 0; i < 4; i++) {
      lastCommandedStates[i] = cmds[i].targetState();
    }
    io.setModuleCommands(cmds, pendingXMode);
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
    lastOdometrySampleCount = feedOdometrySamples(now, imuAccel);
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

  /** Feeds all drained high-rate samples and the loop-time sample into the pose estimator. */
  private int feedOdometrySamples(double now, Translation2d loopImuAccel) {
    int applied = 0;
    for (int i = 0; i < ioInputs.odometrySamples.size(); i++) {
      OdometrySample sample = ioInputs.odometrySamples.get(i);
      if (SampleTimeMath.isDuplicateOrStale(sample.timestampSeconds(), lastOdometryTimestamp)) {
        continue;
      }
      odometry.updateWithTime(
          sample.timestampSeconds(),
          sample.yaw(),
          sample.modulePositions(),
          sample.accelXMps2(),
          sample.accelYMps2(),
          sample.pitchDegrees(),
          sample.rollDegrees());
      lastOdometryTimestamp = sample.timestampSeconds();
      applied++;
    }
    if (applied == 0 || !SampleTimeMath.isDuplicateOrStale(now, lastOdometryTimestamp)) {
      odometry.updateWithTime(
          now,
          ioInputs.yaw,
          ioInputs.modulePositions,
          loopImuAccel.getX(),
          loopImuAccel.getY(),
          ioInputs.pitchDegrees,
          ioInputs.rollDegrees);
      lastOdometryTimestamp = now;
      applied++;
    }
    return applied;
  }

  /** Applies active {@link SpeedModifier}s and off-center pivot conversion to loop intent. */
  private ChassisVelocities resolveIntent(ChassisState state) {
    ChassisVelocities target =
        new ChassisVelocities(pendingSpeeds.vx, pendingSpeeds.vy, pendingSpeeds.omega);
    for (int i = 0; i < pendingModifiers.size(); i++) {
      pendingModifiers.get(i).apply(target, state);
    }
    activeCenterOfRotation = pendingCenterOfRotation;
    if (activeCenterOfRotation.getNorm() > 1e-6) {
      target = ChassisFrameMath.toChassisCenterSpeeds(target, activeCenterOfRotation);
    }
    return target;
  }

  /**
   * Clears self-expiring per-loop speeds, forces, X-mode request, pivot override, and modifiers.
   */
  private void clearLoopIntents() {
    pendingSpeeds = new ChassisVelocities();
    pendingForces = ChassisForces.ZERO;
    pendingXMode = false;
    pendingCenterOfRotation = kOrigin;
    pendingModifiers.clear();
  }

  /** Resets the estimated grip back to profile default and clears persisted {@link Preferences}. */
  void resetEstimatedGrip() {
    dynamics.resetEstimatedMu();
    Preferences.remove(kPersistedGripKey);
  }

  /**
   * Resets the pose estimator to {@code pose} and updates {@code latestPose}.
   *
   * @param pose known field pose
   */
  void resetPose(Pose2d pose) {
    odometry.resetPosition(ioInputs.yaw, ioInputs.modulePositions, pose);
    latestPose = odometry.getEstimatedPosition();
  }

  /**
   * Resets only the estimated heading to {@code angleDegrees} and updates {@code latestPose}.
   *
   * @param angleDegrees field heading in degrees
   */
  void resetHeading(double angleDegrees) {
    odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
    latestPose = odometry.getEstimatedPosition();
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
    boolean fused = odometry.addVisionMeasurement(measurement);
    if (fused) {
      latestPose = odometry.getEstimatedPosition();
    }
    return fused;
  }

  /**
   * Samples the pose history at {@code timestampSeconds}.
   *
   * @param timestampSeconds query timestamp in seconds
   * @return interpolated pose if history exists
   */
  Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return odometry.sampleAt(timestampSeconds);
  }

  /**
   * Records desired robot-relative speeds for this tick only (clearing any external force FF).
   *
   * @param speeds desired robot-relative velocities
   */
  void setTargetSpeeds(ChassisVelocities speeds) {
    setTargetSpeeds(speeds, ChassisForces.ZERO);
  }

  /**
   * Records desired robot-relative speeds and optional force feedforward for this tick only.
   *
   * @param speeds desired robot-relative velocities
   * @param forces optional robot-relative chassis or per-wheel forces (nullable)
   */
  void setTargetSpeeds(ChassisVelocities speeds, ChassisForces forces) {
    pendingSpeeds = new ChassisVelocities(speeds.vx, speeds.vy, speeds.omega);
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
