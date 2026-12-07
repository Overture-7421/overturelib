// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.TargetingWhileMoving;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.StepResult;
import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Traction-, COM-, and battery-aware swerve drivetrain.
 *
 * <p>Configure via {@link SwerveChassisConfig}. Every control loop runs the same physical pipeline
 * regardless of teleop or autonomous:
 *
 * <ol>
 *   <li>Refresh all module and IMU sensors in a single batched CAN call per bus.
 *   <li>Update {@link SlipAwarePoseEstimator} and feed sensors into {@link DrivetrainDynamics}.
 *   <li>Resolve this loop's desired speeds and self-expiring {@link SpeedModifier}s.
 *   <li>Step {@link DrivetrainDynamics} and send the resolved commands across {@link DrivetrainIO}.
 *   <li>Publish telemetry through {@link Logging} and update connection alerts, then clear intents.
 * </ol>
 */
public class SwerveChassis extends SubsystemBase implements AutoCloseable {
  private static final Translation2d kOrigin = new Translation2d();
  private static final double kFieldSkewLeadSeconds = 0.015;
  private static final double kAimRangeFloorMeters = 0.50;
  private static final String kPersistedGripKey = "OvertureLib/Swerve/EstimatedMu";

  private final ChassisProfile profile;
  private final DrivetrainIO io;
  private final DoubleSupplier clockSeconds;
  private final BooleanSupplier enabledSupplier;
  private final Runnable flushHook = this::flushOutputs;
  private final DrivetrainIO.Inputs ioInputs = new DrivetrainIO.Inputs();
  private final SwerveDriveKinematics kinematics;
  private final SlipAwarePoseEstimator odometry;
  private final DrivetrainDynamics dynamics;
  private final HeadingController headingController;
  private final SwerveDodge.Config dodgeConfig;

  private final String[] moduleFeedForwardPaths = new String[4];
  private final String[] moduleAppliedVoltagePaths = new String[4];
  private final SwerveModuleState[] lastCommandedStates = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };

  private Pose2d latestPose = new Pose2d();
  private ChassisSpeeds currentSpeeds = new ChassisSpeeds();
  private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
  private ChassisAccels currentAccels = new ChassisAccels();

  private ChassisSpeeds pendingSpeeds = new ChassisSpeeds();
  private boolean pendingXMode = false;
  private Translation2d pendingCenterOfRotation = kOrigin;
  private Translation2d activeCenterOfRotation = kOrigin;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);

  private boolean acceptingVisionMeasurements = true;
  private boolean characterizing = false;
  private ChassisState latestChassisState = null;
  private boolean outputsFlushed = true;
  private double lastPeriodicTimestamp;
  private double lastAlertTimestamp = 0.0;
  private boolean wasEnabled = false;

  private final SysIdRoutine sysIdRoutine;

  public SwerveChassis(SwerveChassisConfig config) {
    this(
        config,
        new PhoenixDrivetrainIO(Objects.requireNonNull(config, "config")),
        Timer::getFPGATimestamp,
        DriverStation::isEnabled);
  }

  SwerveChassis(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    Objects.requireNonNull(config, "config");
    this.profile = config.profile;
    this.io = Objects.requireNonNull(io, "io");
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
    this.lastPeriodicTimestamp = this.clockSeconds.getAsDouble();
    this.headingController = config.headingController;
    this.dodgeConfig = config.dodgeConfig;

    SwerveChassisConfig.ResolvedModuleConfig[] resolvedMods = config.modules();
    for (int i = 0; i < 4; i++) {
      String name = resolvedMods[i].moduleName();
      moduleFeedForwardPaths[i] = "/Swerve/Modules/" + name + "/FeedForward";
      moduleAppliedVoltagePaths[i] = "/Swerve/Modules/" + name + "/AppliedVoltage";
    }

    this.sysIdRoutine =
        new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(
                volts -> sysIdVoltage(volts.in(Volts)),
                log -> {
                  String[] names = {"frontLeft", "frontRight", "backLeft", "backRight"};
                  for (int i = 0; i < 4; i++) {
                    log.motor(names[i])
                        .voltage(Volts.of(ioInputs.driveVoltagesV[i]))
                        .linearPosition(Meters.of(ioInputs.modulePositions[i].distanceMeters))
                        .linearVelocity(
                            MetersPerSecond.of(ioInputs.moduleStates[i].speedMetersPerSecond));
                  }
                },
                this));

    this.kinematics = new SwerveDriveKinematics(profile.moduleLocations());

    readSensors();
    Rotation2d initialGyro = Objects.requireNonNullElse(getRotation2d(), Rotation2d.kZero);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics,
            initialGyro,
            ioInputs.modulePositions,
            new Pose2d(),
            config.estimatorConfig);

    Rotation2d[] initAngles = {
      ioInputs.moduleStates[0].angle,
      ioInputs.moduleStates[1].angle,
      ioInputs.moduleStates[2].angle,
      ioInputs.moduleStates[3].angle
    };
    this.dynamics =
        new DrivetrainDynamics(
            profile,
            kinematics,
            config.batteryVoltageFloorV,
            config.minDrivetrainBudgetAmps,
            config.maxDrivetrainBudgetAmps,
            config.brakeDragKSAmps,
            config.brakeDragKVAmpsPerWheelRps,
            initAngles);

    if (Preferences.containsKey(kPersistedGripKey)) {
      dynamics.setEstimatedMu(Preferences.getDouble(kPersistedGripKey, profile.defaultCoF()));
    }

    Tunables.publish("/Swerve/Chassis/PoseEstimator", odometry);
    Tunables.publish("/Swerve/Chassis/Dodge", dodgeConfig);
    Tunables.publish(
        "/Swerve/Chassis/Dynamics",
        new ComplexTunable() {
          @Override
          public String getTunableType() {
            return "SwerveDynamics";
          }

          @Override
          public void publishTunable(TunableTable table) {
            table.publishBoolean(
                "ResetGrip",
                () -> false,
                v -> {
                  if (v) {
                    resetEstimatedGrip();
                  }
                },
                TunableConfig.of(TunableOption.GET_ON_CHANGE));
          }
        });

    OvertureLoop.registerPostFlush(flushHook);
  }

  @Override
  public void close() {
    OvertureLoop.unregisterPostFlush(flushHook);
  }

  public Pose2d getEstimatedPose() {
    return latestPose;
  }

  public Pose2d getPoseOf(Translation2d pointInRobotMeters) {
    Objects.requireNonNull(pointInRobotMeters, "pointInRobotMeters");
    return new Pose2d(
        latestPose.getTranslation().plus(pointInRobotMeters.rotateBy(latestPose.getRotation())),
        latestPose.getRotation());
  }

  public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
    return odometry.sampleAt(timestampSeconds);
  }

  public ChassisSpeeds getCurrentSpeeds() {
    return currentSpeeds;
  }

  public ChassisSpeeds getSpeedsOf(Translation2d pointInRobotMeters) {
    Objects.requireNonNull(pointInRobotMeters, "pointInRobotMeters");
    return toPointSpeeds(currentSpeeds, pointInRobotMeters);
  }

  public Translation2d getCenterOfRotation() {
    return activeCenterOfRotation;
  }

  public static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d centerOfRotationMeters) {
    double px = centerOfRotationMeters.getX();
    double py = centerOfRotationMeters.getY();
    return new ChassisSpeeds(
        pointSpeeds.vxMetersPerSecond + pointSpeeds.omegaRadiansPerSecond * py,
        pointSpeeds.vyMetersPerSecond - pointSpeeds.omegaRadiansPerSecond * px,
        pointSpeeds.omegaRadiansPerSecond);
  }

  public static ChassisSpeeds toPointSpeeds(
      ChassisSpeeds centerSpeeds, Translation2d pointInRobotMeters) {
    double px = pointInRobotMeters.getX();
    double py = pointInRobotMeters.getY();
    return new ChassisSpeeds(
        centerSpeeds.vxMetersPerSecond - centerSpeeds.omegaRadiansPerSecond * py,
        centerSpeeds.vyMetersPerSecond + centerSpeeds.omegaRadiansPerSecond * px,
        centerSpeeds.omegaRadiansPerSecond);
  }

  public ChassisAccels getCurrentAccels() {
    return currentAccels;
  }

  private double getGyroOmegaRadiansPerSecond() {
    return ioInputs.gyroOmegaRadPerSec;
  }

  public Rotation2d getRotation2d() {
    return ioInputs.yaw;
  }

  public ChassisSpeeds fieldToRobotRelative(ChassisSpeeds fieldSpeeds) {
    double measuredOmega = getGyroOmegaRadiansPerSecond();
    Rotation2d compensatedHeading =
        latestPose
            .getRotation()
            .plus(Rotation2d.fromRadians(measuredOmega * kFieldSkewLeadSeconds));
    return ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, compensatedHeading);
  }

  public double getMaxModuleSpeed() {
    return profile.maxModuleSpeedMetersPerSec();
  }

  public ChassisProfile getProfile() {
    return profile;
  }

  public boolean isColliding() {
    return dynamics.isColliding(clockSeconds.getAsDouble());
  }

  public double getEstimatedGripMu() {
    return dynamics.getEstimatedMu();
  }

  public void resetEstimatedGrip() {
    dynamics.resetEstimatedMu();
    Preferences.remove(kPersistedGripKey);
  }

  public double getEstimatedBatteryResistanceOhm() {
    return dynamics.getEstimatedBatteryResistanceOhm();
  }

  public double getCurrentDrivetrainBudgetAmps() {
    return dynamics.getCurrentBudgetA();
  }

  public void resetPose(Pose2d pose) {
    odometry.resetPosition(getRotation2d(), ioInputs.modulePositions, pose);
    latestPose = odometry.getEstimatedPosition();
  }

  public void resetOdometry(Pose2d pose) {
    resetPose(pose);
  }

  public void resetHeading(double angleDegrees) {
    odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
    latestPose = odometry.getEstimatedPosition();
  }

  public void resetHeading() {
    resetHeading(0.0);
  }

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

  public void setTargetSpeeds(ChassisSpeeds speeds) {
    pendingSpeeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
  }

  public void requestXMode() {
    pendingXMode = true;
  }

  public void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  public void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    pendingCenterOfRotation =
        Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
  }

  public Command pivotAround(Translation2d centerOfRotationMeters) {
    Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationMeters));
  }

  public Command pivotAround(Supplier<Translation2d> centerOfRotationSupplier) {
    Objects.requireNonNull(centerOfRotationSupplier, "centerOfRotationSupplier");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationSupplier.get()));
  }

  public Command dodge(
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput,
      SwerveDodge.Config config) {
    return SwerveDodge.createCommand(this, holdButton, fieldFlickSupplier, rumbleOutput, config);
  }

  public Command dodge(
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput) {
    return SwerveDodge.createCommand(
        this, holdButton, fieldFlickSupplier, rumbleOutput, dodgeConfig);
  }

  public Command dodge(
      BooleanSupplier holdButton, OverXboxController driver, SwerveDodge.Config config) {
    Objects.requireNonNull(driver, "driver");
    return dodge(holdButton, driver::getFieldOrientedRightStick, driver::setRumble, config);
  }

  public Command dodge(BooleanSupplier holdButton, OverXboxController driver) {
    Objects.requireNonNull(driver, "driver");
    return dodge(holdButton, driver::getFieldOrientedRightStick, driver::setRumble, dodgeConfig);
  }

  public Command driveFieldRelative(
      DoubleSupplier vxMps, DoubleSupplier vyMps, DoubleSupplier omegaRadPerSec) {
    return run(
        () -> {
          ChassisSpeeds robotRel =
              fieldToRobotRelative(
                  new ChassisSpeeds(
                      vxMps.getAsDouble(), vyMps.getAsDouble(), omegaRadPerSec.getAsDouble()));
          setTargetSpeeds(robotRel);
        });
  }

  public Command holdXMode() {
    return run(this::requestXMode);
  }

  public Command aimAt(Supplier<Rotation2d> targetHeading) {
    return aimAt(targetHeading, () -> 0.0);
  }

  public Command aimAt(
      Supplier<Rotation2d> targetHeading, DoubleSupplier targetOmegaFeedforwardRadPerSec) {
    return Commands.run(
        () ->
            addSpeedModifier(
                (desired, state) ->
                    desired.omegaRadiansPerSecond =
                        calculateHeadingOmega(
                            state,
                            targetHeading.get(),
                            targetOmegaFeedforwardRadPerSec.getAsDouble(),
                            0.0)));
  }

  public Command aimAtPoint(Supplier<Translation2d> fieldTargetMeters) {
    return aimAtPoint(fieldTargetMeters, Rotation2d.kZero);
  }

  public Command aimAtPoint(Supplier<Translation2d> fieldTargetMeters, Rotation2d robotFaceOffset) {
    Objects.requireNonNull(fieldTargetMeters, "fieldTargetMeters");
    Objects.requireNonNull(robotFaceOffset, "robotFaceOffset");
    return Commands.run(
        () ->
            addSpeedModifier(
                (desired, state) ->
                    desired.omegaRadiansPerSecond =
                        calculateAimPointOmega(state, fieldTargetMeters.get(), robotFaceOffset)));
  }

  public Command scaleSpeed(double translationScale) {
    return Commands.run(
        () ->
            addSpeedModifier(
                (desired, state) -> {
                  desired.vxMetersPerSecond *= translationScale;
                  desired.vyMetersPerSecond *= translationScale;
                }));
  }

  public double calculateHeadingOmega(
      ChassisState state, Rotation2d targetHeading, double targetOmegaFeedforwardRadPerSec) {
    return calculateHeadingOmega(state, targetHeading, targetOmegaFeedforwardRadPerSec, 0.0);
  }

  public double calculateHeadingOmega(
      ChassisState state,
      Rotation2d targetHeading,
      double targetOmegaFeedforwardRadPerSec,
      double targetAlphaFeedforwardRadPerSec2) {
    double gyroOmega = getGyroOmegaRadiansPerSecond();
    double measuredOmega =
        Double.isFinite(gyroOmega) ? gyroOmega : state.measuredSpeeds().omegaRadiansPerSecond;
    return headingController.calculate(
        state,
        measuredOmega,
        targetHeading,
        targetOmegaFeedforwardRadPerSec,
        targetAlphaFeedforwardRadPerSec2,
        dynamics.getEstimatedMu());
  }

  public double calculateAimPointOmega(
      ChassisState state, Translation2d fieldTargetMeters, Rotation2d robotFaceOffset) {
    Rotation2d heading = state.pose().getRotation();
    Translation2d pos = state.pose().getTranslation();
    Translation2d delta = fieldTargetMeters.minus(pos);
    if (delta.getX() * delta.getX() + delta.getY() * delta.getY() < 1e-6) {
      return 0.0;
    }
    Rotation2d targetHeading = delta.getAngle().plus(robotFaceOffset);

    ChassisSpeeds fieldVel = ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
    if (Math.hypot(fieldVel.vxMetersPerSecond, fieldVel.vyMetersPerSecond) < 0.12) {
      return calculateHeadingOmega(state, targetHeading, 0.0, 0.0);
    }
    double omegaFf =
        TargetingWhileMoving.getFieldAimRate(
            pos, fieldVel, fieldTargetMeters, kAimRangeFloorMeters);
    double alphaFf =
        TargetingWhileMoving.getFieldAimAccel(
            pos, fieldVel, null, fieldTargetMeters, kAimRangeFloorMeters);
    return calculateHeadingOmega(state, targetHeading, omegaFf, alphaFf);
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  characterizing = true;
                  sysIdVoltage(0.0);
                }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.quasistatic(direction))
        .finallyDo(() -> characterizing = false);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  characterizing = true;
                  sysIdVoltage(0.0);
                }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.dynamic(direction))
        .finallyDo(() -> characterizing = false);
  }

  public void sysIdVoltage(double volts) {
    io.setVoltageDriveStraight(volts);
  }

  @Override
  public void periodic() {
    boolean enabled = enabledSupplier.getAsBoolean();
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

    if (!outputsFlushed && latestChassisState != null) {
      flushOutputs();
    }
    readSensors();
    double dt = measurePeriod();
    latestChassisState = updateOdometry(dt);
    outputsFlushed = false;
  }

  public void flushOutputs() {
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
      ChassisSpeeds desired = resolveIntent(state);
      StepResult step =
          dynamics.step(
              desired,
              currentSpeeds,
              activeCenterOfRotation,
              pendingXMode,
              ioInputs.batteryVoltageV,
              state.dtSeconds(),
              state.timestampSeconds());
      ModuleCommand[] cmds = step.moduleCommands();
      for (int i = 0; i < 4; i++) {
        lastCommandedStates[i] = cmds[i].targetState();
      }
      io.setModuleCommands(cmds, pendingXMode);
    }

    publishTelemetryAndAlerts(state.timestampSeconds());
    clearLoopIntents();
    outputsFlushed = true;
  }

  private void readSensors() {
    io.readInputs(ioInputs);
  }

  private double measurePeriod() {
    double now = clockSeconds.getAsDouble();
    double dt = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;
    return (dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  private ChassisState updateOdometry(double dt) {
    double now = clockSeconds.getAsDouble();
    Translation2d imuAccel = ioInputs.linearAccelRobot;
    double ax = imuAccel.getX();
    double ay = imuAccel.getY();

    odometry.updateWithTime(now, getRotation2d(), ioInputs.modulePositions, ax, ay);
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
        getGyroOmegaRadiansPerSecond(),
        imuAccel,
        dt,
        now);

    return new ChassisState(latestPose, currentSpeeds, currentAccels, dt, now);
  }

  private ChassisSpeeds resolveIntent(ChassisState state) {
    ChassisSpeeds target =
        new ChassisSpeeds(
            pendingSpeeds.vxMetersPerSecond,
            pendingSpeeds.vyMetersPerSecond,
            pendingSpeeds.omegaRadiansPerSecond);
    for (int i = 0; i < pendingModifiers.size(); i++) {
      pendingModifiers.get(i).apply(target, state);
    }
    activeCenterOfRotation = pendingCenterOfRotation;
    if (activeCenterOfRotation.getNorm() > 1e-6) {
      target = toChassisCenterSpeeds(target, activeCenterOfRotation);
    }
    return target;
  }

  private void publishTelemetryAndAlerts(double now) {
    Logging.logPose("/Swerve/Chassis/Pose", latestPose, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/DesiredSpeeds",
        dynamics.getCurrentSetpointSpeeds(),
        Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/CurrentSpeeds", currentSpeeds, Logging.Destination.BOTH);

    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedMu",
        dynamics.getEstimatedMu(),
        "",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/EstimatedBatteryR",
        dynamics.getEstimatedBatteryResistanceOhm(),
        "ohm",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Dynamics/CurrentBudgetA",
        dynamics.getCurrentBudgetA(),
        "A",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/CenterOfRotation/X",
        activeCenterOfRotation.getX(),
        "m",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/CenterOfRotation/Y",
        activeCenterOfRotation.getY(),
        "m",
        Logging.Destination.BOTH);

    Logging.logBoolean(
        "/Swerve/Chassis/PoseEstimator/Slipping", odometry.isSlipping(), Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/SlipMagnitude",
        odometry.getSlipMagnitudeMetersPerSecondSquared(),
        "m/s^2",
        Logging.Destination.LOG_ONLY);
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
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/AcceptedVisionFrames",
        odometry.getAcceptedVisionMeasurements(),
        "",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/RejectedVisionFrames",
        odometry.getRejectedVisionMeasurements(),
        "",
        Logging.Destination.LOG_ONLY);

    Logging.logModuleStates(
        "/Swerve/Modules/States", ioInputs.moduleStates, Logging.Destination.BOTH);
    Logging.logModuleStates(
        "/Swerve/Modules/TargetStates", lastCommandedStates, Logging.Destination.BOTH);
    Logging.logModulePositions(
        "/Swerve/Modules/Positions", ioInputs.modulePositions, Logging.Destination.LOG_ONLY);
    for (int i = 0; i < 4; i++) {
      Logging.logDouble(
          moduleFeedForwardPaths[i],
          ioInputs.driveClosedLoopFeedForward[i],
          ioInputs.usesTorqueCurrentControl[i] ? "A" : "V",
          Logging.Destination.LOG_ONLY);
      Logging.logDouble(
          moduleAppliedVoltagePaths[i],
          ioInputs.driveVoltagesV[i],
          "V",
          Logging.Destination.LOG_ONLY);
    }

    if (now - lastAlertTimestamp >= 0.25) {
      lastAlertTimestamp = now;
      io.updateConnectionAlerts();
    }
  }

  private void clearLoopIntents() {
    pendingSpeeds = new ChassisSpeeds();
    pendingXMode = false;
    pendingCenterOfRotation = kOrigin;
    pendingModifiers.clear();
  }
}
