// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.DynamicsMode;
import com.overture.lib.subsystems.swerve.dynamics.BatteryBudget;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.GripEstimator;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpoint;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpointGenerator;
import com.overture.lib.subsystems.swerve.dynamics.WeightTransferModel;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.tunable.Tunables;

/**
 * Traction-, COM-, and battery-aware swerve drivetrain.
 *
 * <p>Configure via {@link SwerveChassisConfig}. Every control loop runs the same physical pipeline
 * regardless of teleop or autonomous:
 *
 * <ol>
 *   <li>Refresh all module and IMU sensors in a single batched CAN call per bus.
 *   <li>Update pose, velocity, acceleration, slip, collision, online grip, and battery budget.
 *   <li>Resolve this loop's desired speeds and self-expiring {@link SpeedModifier}s.
 *   <li>Constrain the step through {@link SwerveSetpointGenerator} and command the four modules.
 *   <li>Publish telemetry and device-connection alerts automatically, then clear per-loop intents.
 * </ol>
 */
public class SwerveChassis extends SubsystemBase {
  private static final Rotation2d[] kXModeAngles = {
    Rotation2d.fromDegrees(45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(-45),
    Rotation2d.fromDegrees(45)
  };

  private final ChassisProfile profile;
  private final DynamicsMode dynamicsMode;
  private final SwerveModule[] modules;
  private final BaseStatusSignal[][] signalGroups;
  private final OverPigeon pigeon;
  private final AccelerationSource accelerationSource;
  private final SwerveDriveKinematics kinematics;
  private final SlipAwarePoseEstimator odometry;
  private final CollisionDetector collisionDetector = new CollisionDetector(1.5, 0.25);
  private final SwerveSetpointGenerator setpointGenerator;
  private final GripEstimator gripEstimator;
  private final BatteryBudget batteryBudget;
  private final HeadingController headingController;

  private final SwerveModulePosition[] modulePositions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  private final SwerveModuleVelocity[] moduleStates = {
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity(),
    new SwerveModuleVelocity()
  };
  private final SwerveModuleVelocity[] targetStates = new SwerveModuleVelocity[4];
  private final double[] driveStatorCurrents = new double[4];

  private Pose2d latestPose = new Pose2d();
  private ChassisVelocities currentSpeeds = new ChassisVelocities();
  private ChassisVelocities lastSpeeds = new ChassisVelocities();
  private ChassisAccels currentAccels = new ChassisAccels();
  private SwerveSetpoint currentSetpoint;

  // Per-loop intents: automatically cleared at the end of every periodic() so interrupted commands
  // can never leave stuck velocities, X-mode, or heading locks behind.
  private ChassisVelocities pendingSpeeds = new ChassisVelocities();
  private boolean pendingXMode = false;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);

  private boolean acceptingVisionMeasurements = true;
  private boolean characterizing = false;
  private double lastPeriodicTimestamp = Timer.getMonotonicTimestamp();
  private double lastAlertTimestamp = 0.0;
  private double stallDurationSeconds = 0.0;
  private double filteredAccelX = 0.0;
  private double filteredAccelY = 0.0;

  private final SysIdRoutine sysIdRoutine;

  public SwerveChassis(SwerveChassisConfig config) {
    Objects.requireNonNull(config, "config");
    this.profile = config.profile;
    this.dynamicsMode = config.dynamicsMode;
    this.pigeon = config.pigeon;
    this.accelerationSource = config.accelerationSource;
    this.headingController = config.headingController;

    this.modules =
        new SwerveModule[] {
          new SwerveModule(config.frontLeft),
          new SwerveModule(config.frontRight),
          new SwerveModule(config.backLeft),
          new SwerveModule(config.backRight)
        };
    this.sysIdRoutine =
        new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(
                volts -> sysIdVoltage(volts.in(Volts)),
                log -> {
                  String[] names = {"frontLeft", "frontRight", "backLeft", "backRight"};
                  for (int i = 0; i < 4; i++) {
                    log.motor(names[i])
                        .voltage(Volts.of(this.modules[i].getVoltageDrive()))
                        .linearPosition(Meters.of(this.modules[i].getPosition().distance))
                        .linearVelocity(MetersPerSecond.of(this.modules[i].getState().velocity));
                  }
                },
                this));
    this.signalGroups = buildSignalGroups(this.modules);

    this.kinematics = new SwerveDriveKinematics(profile.moduleLocations());
    this.setpointGenerator = new SwerveSetpointGenerator(profile, kinematics);
    this.gripEstimator = new GripEstimator(profile);
    this.batteryBudget =
        new BatteryBudget(
            config.batteryVoltageFloorV,
            config.minDrivetrainBudgetAmps,
            config.maxDrivetrainBudgetAmps);

    readSensors();
    Rotation2d initialGyro = Objects.requireNonNullElse(getRotation2d(), Rotation2d.ZERO);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics, initialGyro, modulePositions, new Pose2d(), config.estimatorConfig);
    Tunables.publish("/Swerve/Chassis/PoseEstimator", odometry);

    Rotation2d[] initAngles = {
      moduleStates[0].angle, moduleStates[1].angle, moduleStates[2].angle, moduleStates[3].angle
    };
    this.currentSetpoint = SwerveSetpoint.stationary(initAngles, profile.massKg());
  }

  private static BaseStatusSignal[][] buildSignalGroups(SwerveModule[] mods) {
    boolean oneBus = true;
    for (int i = 1; i < mods.length; i++) {
      oneBus &= mods[i].getCanBus().equals(mods[0].getCanBus());
    }
    if (oneBus) {
      BaseStatusSignal[] all =
          Arrays.stream(mods)
              .flatMap(m -> Arrays.stream(m.getInputSignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[mods.length][];
    for (int i = 0; i < mods.length; i++) {
      groups[i] = mods[i].getInputSignals();
    }
    return groups;
  }

  /* ============================= Public State & Geometry API ============================= */

  public Pose2d getEstimatedPose() {
    return latestPose;
  }

  public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
    return odometry.sampleAt(timestampSeconds);
  }

  public ChassisVelocities getCurrentSpeeds() {
    return currentSpeeds;
  }

  public ChassisAccels getCurrentAccels() {
    return currentAccels;
  }

  public Rotation2d getRotation2d() {
    return pigeon.getRotation2d();
  }

  public double getMaxModuleSpeed() {
    return profile.maxModuleSpeedMetersPerSec();
  }

  public ChassisProfile getProfile() {
    return profile;
  }

  public boolean isColliding() {
    return collisionDetector.isColliding(Timer.getMonotonicTimestamp());
  }

  public double getEstimatedGripMu() {
    return gripEstimator.getEstimatedMu();
  }

  public double getEstimatedBatteryResistanceOhm() {
    return batteryBudget.getEstimatedResistanceOhm();
  }

  public double getCurrentDrivetrainBudgetAmps() {
    return batteryBudget.getCurrentBudgetA();
  }

  /* ============================ Pose & Vision Integration ============================ */

  public void resetPose(Pose2d pose) {
    odometry.resetPosition(getRotation2d(), modulePositions, pose);
    latestPose = odometry.getEstimatedPosition();
  }

  public void resetOdometry(Pose2d pose) {
    resetPose(pose);
  }

  /** Resets only the estimated heading, preserving X/Y position and latency history. */
  public void resetHeading(double angleDegrees) {
    odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
    latestPose = odometry.getEstimatedPosition();
  }

  public void resetHeading() {
    resetHeading(0.0);
  }

  /** Evaluates alliance at command execution time (not construction time). */
  public Command resetHeadingCommand() {
    return Commands.runOnce(() -> resetHeading(UtilityFunctions.isRedAlliance() ? 180.0 : 0.0));
  }

  public void setAcceptingVisionMeasurements(boolean accepting) {
    this.acceptingVisionMeasurements = accepting;
  }

  public boolean addVisionMeasurement(VisionMeasurement measurement) {
    if (!acceptingVisionMeasurements) {
      return false;
    }
    boolean fused = odometry.addVisionMeasurement(measurement);
    if (fused) {
      latestPose = odometry.getEstimatedPosition();
    }
    return fused;
  }

  public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
    return odometry.getLearnedCameraOffset(cameraId);
  }

  /* ============================ Per-Loop Intent & Modifiers ============================ */

  /** Requests robot-relative speeds for this loop only (auto-clears after periodic). */
  public void setTargetSpeeds(ChassisVelocities speeds) {
    pendingSpeeds = new ChassisVelocities(speeds.vx, speeds.vy, speeds.omega);
  }

  /** Requests X-mode braking for this loop only (auto-clears after periodic). */
  public void requestXMode() {
    pendingXMode = true;
  }

  /** Adds a self-expiring speed modifier for this loop only. */
  public void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  /** Drives field-relative from velocity suppliers (m/s, m/s, rad/s). */
  public Command driveFieldRelative(
      DoubleSupplier vxMps, DoubleSupplier vyMps, DoubleSupplier omegaRadPerSec) {
    return run(() -> {
      ChassisVelocities robotRel =
          new ChassisVelocities(
                  vxMps.getAsDouble(), vyMps.getAsDouble(), omegaRadPerSec.getAsDouble())
              .toRobotRelative(getEstimatedPose().getRotation());
      setTargetSpeeds(robotRel);
    });
  }

  /** Holds the wheels in an X formation for as long as the command runs; auto-releases on end. */
  public Command holdXMode() {
    return run(this::requestXMode);
  }

  /**
   * Layers heading-lock onto whatever is driving the chassis (teleop or auto path). Does not
   * require the chassis and auto-expires the instant the command ends.
   */
  public Command aimAt(Supplier<Rotation2d> targetHeading) {
    return aimAt(targetHeading, () -> 0.0);
  }

  /** Layers heading-lock with target angular-rate feedforward (e.g. from TargetingWhileMoving). */
  public Command aimAt(
      Supplier<Rotation2d> targetHeading, DoubleSupplier targetOmegaFeedforwardRadPerSec) {
    return Commands.run(() ->
        addSpeedModifier((desired, state) ->
            desired.omega =
                headingController.calculate(
                    state.pose().getRotation(),
                    state.measuredSpeeds().omega,
                    targetHeading.get(),
                    targetOmegaFeedforwardRadPerSec.getAsDouble())));
  }

  /** Layers a translation speed multiplier (e.g. slow mode); auto-expires on release. */
  public Command scaleSpeed(double translationScale) {
    return Commands.run(() ->
        addSpeedModifier((desired, state) -> {
          desired.vx *= translationScale;
          desired.vy *= translationScale;
        }));
  }

  /**
   * Helper for commands (such as Launch/VisionAlign) to compute heading omega using the chassis
   * controller.
   */
  public double calculateHeadingOmega(
      ChassisState state, Rotation2d targetHeading, double targetOmegaFeedforwardRadPerSec) {
    return headingController.calculate(
        state.pose().getRotation(),
        state.measuredSpeeds().omega,
        targetHeading,
        targetOmegaFeedforwardRadPerSec);
  }

  /* =============================== SysId Characterization =============================== */

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(() -> {
              characterizing = true;
              sysIdVoltage(0.0);
            }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.quasistatic(direction))
        .finallyDo(() -> characterizing = false);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(() -> {
              characterizing = true;
              sysIdVoltage(0.0);
            }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.dynamic(direction))
        .finallyDo(() -> characterizing = false);
  }

  public void sysIdVoltage(double volts) {
    for (SwerveModule m : modules) {
      m.setVoltageDriveStraight(volts);
    }
  }

  /* =============================== Control Loop (Intent) =============================== */

  @Override
  public void periodic() {
    readSensors();
    double dt = measurePeriod();
    ChassisState state = updateOdometry(dt);

    if (!characterizing) {
      ChassisVelocities desired = resolveIntent(state);
      SwerveSetpoint setpoint = constrainDynamics(desired, state);
      applySetpoint(setpoint);
    }

    publishTelemetryAndAlerts(state.timestampSeconds());
    clearLoopIntents();
  }

  private void readSensors() {
    for (BaseStatusSignal[] group : signalGroups) {
      BaseStatusSignal.refreshAll(group);
    }
    for (int i = 0; i < 4; i++) {
      modules[i].readInputs();
      modulePositions[i] = modules[i].getPosition();
      moduleStates[i] = modules[i].getState();
      driveStatorCurrents[i] = modules[i].getDriveStatorCurrentAmps();
    }
  }

  private double measurePeriod() {
    double now = Timer.getMonotonicTimestamp();
    double dt = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;
    return (dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  private ChassisState updateOdometry(double dt) {
    double now = Timer.getMonotonicTimestamp();
    Translation2d imuAccel = accelerationSource.getLinearAccelerationMetersPerSecondSquared();
    double ax = imuAccel.getX();
    double ay = imuAccel.getY();
    double accelMag =
        (Double.isFinite(ax) && Double.isFinite(ay)) ? Math.hypot(ax, ay) : Double.NaN;

    if (Double.isFinite(accelMag)) {
      collisionDetector.update(accelMag / OverPigeon.kStandardGravityMetersPerSecondSquared, now);
    }

    odometry.updateWithTime(now, getRotation2d(), modulePositions, ax, ay);
    latestPose = odometry.getEstimatedPosition();
    currentSpeeds = kinematics.toChassisVelocities(moduleStates);
    currentAccels = new ChassisAccels(currentSpeeds, lastSpeeds, dt);
    lastSpeeds = currentSpeeds;

    // Track filtered actual horizontal acceleration (IMU when available, else wheel-derived)
    // for real-time weight-transfer normal load estimation.
    double rawAx = Double.isFinite(ax) ? ax : currentAccels.axMetersPerSecondSquared;
    double rawAy = Double.isFinite(ay) ? ay : currentAccels.ayMetersPerSecondSquared;
    double accelAlpha = Math.clamp(dt / (0.02 + dt), 0.25, 0.75);
    filteredAccelX += accelAlpha * (rawAx - filteredAccelX);
    filteredAccelY += accelAlpha * (rawAy - filteredAccelY);

    if (dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE) {
      if (!collisionDetector.isColliding(now)) {
        double gyroOmega = pigeon.getAngularVelocityZRadiansPerSecond();
        gripEstimator.update(
            moduleStates,
            driveStatorCurrents,
            currentSetpoint.wheelNormalLoadsN,
            gyroOmega,
            accelMag,
            dt);
      }
      double totalDriveSupplyA = 0.0;
      for (SwerveModule m : modules) {
        totalDriveSupplyA += Math.max(0.0, m.getDriveSupplyCurrentAmps());
      }
      batteryBudget.update(RobotController.getBatteryVoltage(), totalDriveSupplyA);
    }

    return new ChassisState(latestPose, currentSpeeds, currentAccels, dt, now);
  }

  private ChassisVelocities resolveIntent(ChassisState state) {
    ChassisVelocities target =
        new ChassisVelocities(pendingSpeeds.vx, pendingSpeeds.vy, pendingSpeeds.omega);
    for (int i = 0; i < pendingModifiers.size(); i++) {
      pendingModifiers.get(i).apply(target, state);
    }
    return target;
  }

  private SwerveSetpoint constrainDynamics(ChassisVelocities desired, ChassisState state) {
    if (pendingXMode) {
      SwerveModuleVelocity[] xStates = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        xStates[i] = new SwerveModuleVelocity(0.0, kXModeAngles[i]);
      }
      currentSetpoint =
          new SwerveSetpoint(
              new ChassisVelocities(),
              xStates,
              new double[4],
              new double[4],
              currentSetpoint.wheelNormalLoadsN,
              0.0);
      return currentSetpoint;
    }

    if (dynamicsMode == DynamicsMode.LEGACY_KINEMATIC) {
      SwerveModuleVelocity[] states =
          kinematics.toSwerveModuleVelocities(desired.discretize(state.dtSeconds()));
      SwerveDriveKinematics.desaturateWheelVelocities(states, getMaxModuleSpeed());
      double[] ffAccels = new double[4];
      for (int i = 0; i < 4; i++) {
        ffAccels[i] =
            (states[i].velocity - currentSetpoint.moduleStates[i].velocity) / state.dtSeconds();
      }
      currentSetpoint =
          new SwerveSetpoint(
              desired, states, new double[4], ffAccels, currentSetpoint.wheelNormalLoadsN, 0.0);
      return currentSetpoint;
    }

    double battV = RobotController.getBatteryVoltage();
    double mu =
        dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE
            ? gripEstimator.getEstimatedMu()
            : profile.defaultCoF();
    double budgetA =
        dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE
            ? batteryBudget.getCurrentBudgetA()
            : Double.POSITIVE_INFINITY;
    // Sustained wall/defense stall protection: if the robot is pinned (< 0.25 m/s) for > 0.25 s
    // while commanding > 1.0 m/s, trim supply budget so motors don't waste battery spinning in
    // place.
    double measSpeed = Math.hypot(currentSpeeds.vx, currentSpeeds.vy);
    double desSpeed = Math.hypot(desired.vx, desired.vy);
    if (desSpeed > 1.0 && measSpeed < 0.25) {
      stallDurationSeconds += state.dtSeconds();
    } else {
      stallDurationSeconds = 0.0;
    }
    if (dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE && stallDurationSeconds >= 0.25) {
      budgetA = Math.min(budgetA, 55.0);
    }
    double[] gripScale =
        dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE ? gripEstimator.getWheelGripScale() : null;

    // Re-anchor setpoint velocity toward measured speeds on impact or large external disturbance
    // (bump, wall, defense) while keeping module states consistent with the anchored velocity.
    double vErr =
        Math.hypot(
            currentSetpoint.chassisSpeeds.vx - currentSpeeds.vx,
            currentSetpoint.chassisSpeeds.vy - currentSpeeds.vy);
    SwerveSetpoint seedSetpoint = currentSetpoint;
    boolean colliding = collisionDetector.isColliding(state.timestampSeconds());
    if (colliding || vErr > 1.2) {
      double blend = colliding ? 0.65 : Math.min(0.4, (vErr - 1.2) * 0.35);
      ChassisVelocities anchored =
          new ChassisVelocities(
              currentSetpoint.chassisSpeeds.vx
                  + blend * (currentSpeeds.vx - currentSetpoint.chassisSpeeds.vx),
              currentSetpoint.chassisSpeeds.vy
                  + blend * (currentSpeeds.vy - currentSetpoint.chassisSpeeds.vy),
              currentSetpoint.chassisSpeeds.omega
                  + blend * (currentSpeeds.omega - currentSetpoint.chassisSpeeds.omega));
      SwerveModuleVelocity[] anchoredMods = kinematics.toSwerveModuleVelocities(anchored);
      for (int i = 0; i < 4; i++) {
        if (Math.abs(anchoredMods[i].velocity) < 1e-3) {
          anchoredMods[i] = new SwerveModuleVelocity(0.0, currentSetpoint.moduleStates[i].angle);
        } else {
          anchoredMods[i] = anchoredMods[i].optimize(currentSetpoint.moduleStates[i].angle);
        }
      }
      seedSetpoint =
          new SwerveSetpoint(
              anchored,
              anchoredMods,
              currentSetpoint.wheelFeedforwardNewtons,
              currentSetpoint.wheelFeedforwardAccelMps2,
              currentSetpoint.wheelNormalLoadsN,
              currentSetpoint.estimatedDrivetrainSupplyCurrentA);
    }

    currentSetpoint =
        setpointGenerator.generate(
            seedSetpoint, desired, state.dtSeconds(), battV, mu, budgetA, gripScale);
    return currentSetpoint;
  }

  private void applySetpoint(SwerveSetpoint setpoint) {
    double ampsPerNewton = profile.statorAmpsPerNewton();
    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double motorROhms =
        Math.max(
            0.01,
            profile.driveMotor().nominalVoltage / Math.max(1.0, profile.driveMotor().stallCurrent));
    double wheelCirc = Math.PI * 2.0 * profile.wheelRadiusMeters();
    double battV = Math.clamp(RobotController.getBatteryVoltage(), 6.0, 14.0);

    // Direct grip- and battery-clamped TorqueCurrentFOC path when dynamics + FOC are active:
    // lets heavy wheels use their full transferred normal load (> 80 A) while strictly capping
    // light wheels at mu * N_i and guaranteeing total accelerating supply stays within budget.
    boolean useDirectGripTorque =
        dynamicsMode != DynamicsMode.LEGACY_KINEMATIC && modules[0].isUsingTorqueCurrentControl();
    if (useDirectGripTorque) {
      double mu =
          dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE
              ? gripEstimator.getEstimatedMu()
              : profile.defaultCoF();
      double[] gripTrim =
          dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE
              ? gripEstimator.getWheelGripScale()
              : null;
      double budgetA =
          dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE
              ? batteryBudget.getCurrentBudgetA()
              : Double.POSITIVE_INFINITY;
      if (dynamicsMode == DynamicsMode.TRACTION_AND_ONLINE && stallDurationSeconds >= 0.25) {
        budgetA = Math.min(budgetA, 55.0);
      }

      double derivedKV = profile.derivedKVVoltsPerWheelRps();
      double kpAccelAmpsPerRps = Math.clamp(0.70 * derivedKV / motorROhms, 18.0, 26.0);
      double kpBrakeAmpsPerRps = Math.clamp(1.30 * derivedKV / motorROhms, 36.0, 48.0);
      double statorCeilingA = profile.statorCurrentLimitAmps();
      // Compute real-time normal loads from actual measured acceleration (weight transfer follows
      // true acceleration, not commanded acceleration — so if one axle saturates, the other axle
      // automatically knows its real remaining normal load and picks up the slack).
      double[] liveLoadsN =
          WeightTransferModel.computeNormalLoads(
              profile, profile.currentCenterOfMass(), filteredAccelX, filteredAccelY);

      SwerveModuleVelocity[] conditioned = new SwerveModuleVelocity[4];
      double[] cmdAmps = new double[4];
      double[] wheelVels = new double[4];
      double totalPosSupplyA = 0.0;

      for (int i = 0; i < 4; i++) {
        SwerveModuleVelocity raw = setpoint.moduleStates[i];
        SwerveModuleVelocity cond = modules[i].conditionTargetState(raw);
        conditioned[i] = cond;
        boolean flipped = SwerveModule.wasAngleFlipped(raw.angle, cond.angle);
        double sign = flipped ? -1.0 : 1.0;

        double measVel = modules[i].getState().velocity;
        wheelVels[i] = measVel;
        double vErrRps = (cond.velocity - measVel) / wheelCirc;
        double targetRps = cond.velocity / wheelCirc;

        double ffAmps = sign * setpoint.wheelFeedforwardNewtons[i] * ampsPerNewton;
        boolean braking = (vErrRps * measVel) < -0.05 || (ffAmps * measVel) < -5.0;
        double dragAmps =
            (!braking && Math.abs(cond.velocity) > 0.05)
                ? Math.copySign(2.0, cond.velocity) + 0.5 * targetRps
                : 0.0;
        double kpUse = braking ? kpBrakeAmpsPerRps : kpAccelAmpsPerRps;
        double rawAmps = ffAmps + kpUse * vErrRps + dragAmps;

        // Per-wheel tire grip limit from live measured weight transfer: mu * N_i_live * gripTrim.
        double trim = gripTrim != null ? gripTrim[i] : 1.0;
        double gripLimitN = 0.96 * mu * liveLoadsN[i] * trim;
        double gripLimitA = Math.clamp(gripLimitN * ampsPerNewton, 12.0, statorCeilingA);
        cmdAmps[i] = Math.clamp(rawAmps, -gripLimitA, gripLimitA);

        if (cmdAmps[i] * measVel > 0.0) {
          totalPosSupplyA +=
              profile.estimateSupplyCurrentAmps(cmdAmps[i] * newtonsPerAmp, measVel, battV);
        }
      }

      // Enforce live battery supply budget strictly on positive accelerating power draw
      // (braking draws no battery supply power and keeps 100% full grip force).
      double supplyScale =
          (Double.isFinite(budgetA) && totalPosSupplyA > budgetA + 1e-3)
              ? Math.clamp(budgetA / totalPosSupplyA, 0.15, 1.0)
              : 1.0;

      for (int i = 0; i < 4; i++) {
        double amps = cmdAmps[i];
        if (supplyScale < 1.0 && amps * wheelVels[i] > 0.0) {
          amps *= supplyScale;
        }
        // Anti-overspeed duty cap: when accelerating, cap duty cycle just above target wheel
        // back-EMF + IR drop so a wheel that briefly unloads over a bump cannot spin up wildly.
        double maxDuty = 1.0;
        if (amps * wheelVels[i] >= 0.0 && Math.abs(conditioned[i].velocity) > 0.05) {
          double targetRotorOmega =
              (Math.abs(conditioned[i].velocity) / profile.wheelRadiusMeters())
                  * profile.driveGearRatio();
          double targetBackEmf = targetRotorOmega / profile.driveMotor().Kv;
          double neededV = targetBackEmf + Math.abs(amps) * motorROhms + 1.5;
          maxDuty = Math.clamp(neededV / battV, 0.30, 1.0);
        }
        modules[i].setDirectTorqueCurrentState(conditioned[i], amps, maxDuty, pendingXMode);
      }
      return;
    }

    for (int i = 0; i < 4; i++) {
      double ffAmps = setpoint.wheelFeedforwardNewtons[i] * ampsPerNewton;
      double ffVolts = Math.clamp(ffAmps * motorROhms, -4.0, 4.0);
      // When actively braking (feedforward opposes wheel motion), cancel forward kS/kV drag terms
      // which Phoenix applies in the direction of velocity and would otherwise oppose deceleration.
      double wheelVel = setpoint.moduleStates[i].velocity;
      if (ffAmps * wheelVel < -5.0) {
        ffVolts -= Math.copySign(0.25, wheelVel);
        double wheelRpsAbs = Math.abs(wheelVel) / wheelCirc;
        ffAmps -= Math.copySign(2.0 + 0.5 * wheelRpsAbs, wheelVel);
      }
      modules[i].setState(
          setpoint.moduleStates[i],
          setpoint.wheelFeedforwardAccelMps2[i],
          ffAmps,
          ffVolts,
          pendingXMode);
    }
  }

  private void publishTelemetryAndAlerts(double now) {
    Logging.logPose("/Swerve/Chassis/Pose", latestPose, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/DesiredSpeeds", currentSetpoint.chassisSpeeds, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/CurrentSpeeds", currentSpeeds, Logging.Destination.BOTH);

    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedMu",
        gripEstimator.getEstimatedMu(),
        "",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedBatteryR",
        batteryBudget.getEstimatedResistanceOhm(),
        "ohm",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/CurrentBudgetA",
        batteryBudget.getCurrentBudgetA(),
        "A",
        Logging.Destination.BOTH);

    Logging.logBoolean(
        "/Swerve/Chassis/PoseEstimator/Slipping", odometry.isSlipping(), Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/PositionStdDev",
        odometry.getPositionStdDevMeters(),
        "m",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/HeadingStdDev",
        odometry.getHeadingStdDevRadians(),
        "rad",
        Logging.Destination.LOG_ONLY);

    Logging.logModuleStates("/Swerve/Modules/States", moduleStates, Logging.Destination.BOTH);
    for (int i = 0; i < 4; i++) {
      targetStates[i] = modules[i].getTargetState();
      modules[i].logTelemetry();
    }
    Logging.logModuleStates("/Swerve/Modules/TargetStates", targetStates, Logging.Destination.BOTH);
    Logging.logModulePositions(
        "/Swerve/Modules/Positions", modulePositions, Logging.Destination.LOG_ONLY);

    // Poll hardware connection alerts at 2 Hz instead of every 20 ms loop.
    if (now - lastAlertTimestamp >= 0.5) {
      lastAlertTimestamp = now;
      pigeon.updateConnectionAlert();
      for (SwerveModule m : modules) {
        m.updateConnectionAlerts();
      }
    }
  }

  private void clearLoopIntents() {
    pendingSpeeds = new ChassisVelocities();
    pendingXMode = false;
    pendingModifiers.clear();
  }
}
