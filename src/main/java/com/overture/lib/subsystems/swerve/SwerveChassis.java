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

  /**
   * Constructs a {@code SwerveChassis} wired to real Phoenix 6 hardware via {@link
   * PhoenixDrivetrainIO}, initializes {@link SlipAwarePoseEstimator} and {@link
   * DrivetrainDynamics}, publishes dashboard tunables, and registers its same-tick flush hook with
   * {@link OvertureLoop}. Call {@code super(config)} from your robot's {@code Chassis} subclass
   * constructor.
   *
   * @param config complete declarative drivetrain configuration built via {@link
   *     SwerveChassisConfig#builder()}
   */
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

  /**
   * Unregisters this chassis's post-scheduler flush hook from {@link OvertureLoop}. Call in unit
   * test teardown or when disposing of a temporary chassis instance.
   */
  @Override
  public void close() {
    OvertureLoop.unregisterPostFlush(flushHook);
  }

  /**
   * Returns the latest fused field-relative robot pose from {@link SlipAwarePoseEstimator}. Pass
   * this to path followers (PathPlanner/BLine), shooter range math, auto-align commands, or
   * field-zone triggers.
   *
   * @return estimated field pose of the robot center (meters, radians)
   */
  public Pose2d getEstimatedPose() {
    return latestPose;
  }

  /**
   * Returns the current field-relative pose of a fixed point mounted on the robot (for example, a
   * turret pivot, intake roller, or scoring end-effector). Use this when measuring distance or
   * aligning an off-center mechanism to a field target.
   *
   * @param pointInRobotMeters offset from robot center in the robot frame (+X forward, +Y left), in
   *     meters
   * @return field pose of that point with the robot's current heading
   */
  public Pose2d getPoseOf(Translation2d pointInRobotMeters) {
    Objects.requireNonNull(pointInRobotMeters, "pointInRobotMeters");
    return new Pose2d(
        latestPose.getTranslation().plus(pointInRobotMeters.rotateBy(latestPose.getRotation())),
        latestPose.getRotation());
  }

  /**
   * Samples the pose history at a past FPGA timestamp by interpolating between recent snapshots.
   * Use this to look up where the robot was when a delayed camera or sensor sample was captured.
   *
   * @param timestampSeconds past timestamp in seconds
   * @return interpolated pose at {@code timestampSeconds}, or {@link Optional#empty()} if no
   *     odometry history has been recorded yet
   */
  public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
    return odometry.sampleAt(timestampSeconds);
  }

  /**
   * Returns the latest measured robot-relative chassis speeds computed from wheel encoders and
   * kinematics. Pass this to path followers, {@link TargetingWhileMoving}, or speed-gated commands.
   *
   * @return measured robot-relative speeds (m/s, rad/s)
   */
  public ChassisSpeeds getCurrentSpeeds() {
    return currentSpeeds;
  }

  /**
   * Returns the robot-relative velocity of an off-center point on the robot ({@code v_center +
   * omega x r}). Use this to check how fast an intake, bumper corner, or turret is moving while the
   * chassis is spinning.
   *
   * @param pointInRobotMeters offset from robot center in the robot frame (+X forward, +Y left), in
   *     meters
   * @return velocity of that point in the robot frame (m/s, rad/s)
   */
  public ChassisSpeeds getSpeedsOf(Translation2d pointInRobotMeters) {
    Objects.requireNonNull(pointInRobotMeters, "pointInRobotMeters");
    return toPointSpeeds(currentSpeeds, pointInRobotMeters);
  }

  /**
   * Returns the active robot-frame center of rotation from the most recent flushed tick ({@link
   * Translation2d#kZero} during normal driving). Use this in telemetry or custom commands that need
   * to know whether the robot is currently pivoting around an offset point.
   *
   * @return active center of rotation in robot coordinates (meters)
   */
  public Translation2d getCenterOfRotation() {
    return activeCenterOfRotation;
  }

  /**
   * Converts speeds specified at an off-center pivot point into equivalent speeds at the chassis
   * center. Used internally when {@link #setCenterOfRotation(Translation2d)} is active, and useful
   * for custom pivot-point math.
   *
   * @param pointSpeeds desired speeds at {@code centerOfRotationMeters}
   * @param centerOfRotationMeters pivot offset in the robot frame (+X forward, +Y left), in meters
   * @return equivalent speeds at the chassis center
   */
  public static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d centerOfRotationMeters) {
    double px = centerOfRotationMeters.getX();
    double py = centerOfRotationMeters.getY();
    return new ChassisSpeeds(
        pointSpeeds.vxMetersPerSecond + pointSpeeds.omegaRadiansPerSecond * py,
        pointSpeeds.vyMetersPerSecond - pointSpeeds.omegaRadiansPerSecond * px,
        pointSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Converts chassis-center speeds into the velocity of a specific point on the robot. Use this to
   * calculate the linear speed of a mounted mechanism or bumper corner during rotation.
   *
   * @param centerSpeeds speeds at the chassis center
   * @param pointInRobotMeters point offset in the robot frame (+X forward, +Y left), in meters
   * @return equivalent speeds at {@code pointInRobotMeters}
   */
  public static ChassisSpeeds toPointSpeeds(
      ChassisSpeeds centerSpeeds, Translation2d pointInRobotMeters) {
    double px = pointInRobotMeters.getX();
    double py = pointInRobotMeters.getY();
    return new ChassisSpeeds(
        centerSpeeds.vxMetersPerSecond - centerSpeeds.omegaRadiansPerSecond * py,
        centerSpeeds.vyMetersPerSecond + centerSpeeds.omegaRadiansPerSecond * px,
        centerSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Returns the latest measured robot-relative chassis accelerations differentiated over the actual
   * loop period. Convert with {@link ChassisAccels#fromRobotRelativeAccels} when feeding field
   * acceleration into {@link TargetingWhileMoving}.
   *
   * @return measured robot-relative chassis accelerations (m/s^2, rad/s^2)
   */
  public ChassisAccels getCurrentAccels() {
    return currentAccels;
  }

  private double getGyroOmegaRadiansPerSecond() {
    return ioInputs.gyroOmegaRadPerSec;
  }

  /**
   * Returns the raw latency-compensated gyro heading from the Pigeon 2. Prefer {@code
   * getEstimatedPose().getRotation()} for field-relative aiming or vision-corrected heading; use
   * this when inspecting raw IMU yaw directly.
   *
   * @return raw gyro yaw angle
   */
  public Rotation2d getRotation2d() {
    return ioInputs.yaw;
  }

  /**
   * Converts field-relative speeds into robot-relative speeds using a small angular lead ({@code 15
   * ms}) to cancel spin skew while turning and strafing simultaneously. Call this inside custom
   * field-oriented teleop or auto-align commands before calling {@link
   * #setTargetSpeeds(ChassisSpeeds)}.
   *
   * @param fieldSpeeds desired field-relative speeds (m/s, rad/s)
   * @return skew-compensated robot-relative speeds
   */
  public ChassisSpeeds fieldToRobotRelative(ChassisSpeeds fieldSpeeds) {
    double measuredOmega = getGyroOmegaRadiansPerSecond();
    Rotation2d compensatedHeading =
        latestPose
            .getRotation()
            .plus(Rotation2d.fromRadians(measuredOmega * kFieldSkewLeadSeconds));
    return ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, compensatedHeading);
  }

  /**
   * Returns the theoretical maximum linear wheel speed (m/s) derived from the drive motor, gear
   * ratio, and wheel diameter. Use this to scale normalized {@code [-1, 1]} joystick axes into
   * physical m/s commands.
   *
   * @return maximum module linear speed in meters per second
   */
  public double getMaxModuleSpeed() {
    return profile.maxModuleSpeedMetersPerSec();
  }

  /**
   * Returns the immutable physical {@link ChassisProfile} built from this chassis's configuration.
   * Use this when other commands or helpers need CAD geometry, mass, or speed limits without
   * duplicating constants.
   *
   * @return physical drivetrain profile
   */
  public ChassisProfile getProfile() {
    return profile;
  }

  /**
   * Returns whether the drivetrain recently experienced an impact exceeding the collision
   * threshold. Use this to pause delicate scoring actions or trigger driver feedback after being
   * hit by a defender.
   *
   * @return {@code true} while a recent collision hold window is active
   */
  public boolean isColliding() {
    return dynamics.isColliding(clockSeconds.getAsDouble());
  }

  /**
   * Returns the live online-adapted tire-carpet coefficient of friction ({@code mu}). Use this for
   * diagnostics or verifying whether the robot detected slick vs. grippy carpet during practice.
   *
   * @return estimated carpet friction coefficient {@code mu}
   */
  public double getEstimatedGripMu() {
    return dynamics.getEstimatedMu();
  }

  /**
   * Resets the online carpet grip estimate back to the profile default and clears the persisted
   * value in {@link Preferences}. Call this (or toggle {@code /Swerve/Chassis/Dynamics/ResetGrip}
   * on the dashboard) when swapping to brand-new wheels or moving to a very different floor
   * surface.
   */
  public void resetEstimatedGrip() {
    dynamics.resetEstimatedMu();
    Preferences.remove(kPersistedGripKey);
  }

  /**
   * Returns the live estimated battery internal resistance in ohms. Use this for pit diagnostics or
   * spotting a worn-out battery during practice.
   *
   * @return estimated battery internal resistance, in ohms
   */
  public double getEstimatedBatteryResistanceOhm() {
    return dynamics.getEstimatedBatteryResistanceOhm();
  }

  /**
   * Returns the current safe total drivetrain supply-current budget in amps computed by the
   * brownout-prevention model. Use this for power telemetry or checking if battery sag is currently
   * limiting acceleration.
   *
   * @return current allowed total drivetrain supply current, in amps
   */
  public double getCurrentDrivetrainBudgetAmps() {
    return dynamics.getCurrentBudgetA();
  }

  /**
   * Places the robot's pose estimator at a known field pose while keeping learned camera offsets.
   * Pass {@code chassis::resetPose} to path followers (PathPlanner/BLine) at the start of
   * autonomous when placing the robot at a known starting pose.
   *
   * @param pose known robot pose on the field
   */
  public void resetPose(Pose2d pose) {
    odometry.resetPosition(getRotation2d(), ioInputs.modulePositions, pose);
    latestPose = odometry.getEstimatedPosition();
  }

  /**
   * Alias for {@link #resetPose(Pose2d)}. Use either method to reset the estimated pose to a known
   * field location.
   *
   * @param pose known robot pose on the field
   */
  public void resetOdometry(Pose2d pose) {
    resetPose(pose);
  }

  /**
   * Resets only the robot's estimated field heading to {@code angleDegrees} without changing its
   * X/Y field position. Use this to re-zero field-oriented drive or when a vision yaw watchdog
   * corrects gyro drift.
   *
   * @param angleDegrees new field heading in degrees ({@code 0} faces away from the blue wall,
   *     {@code 180} faces toward the blue wall)
   */
  public void resetHeading(double angleDegrees) {
    odometry.resetRotation(Rotation2d.fromDegrees(angleDegrees));
    latestPose = odometry.getEstimatedPosition();
  }

  /**
   * Resets only the robot's estimated field heading to {@code 0.0} degrees (facing away from the
   * blue alliance wall). Call at the end of your {@code Chassis} constructor or during bench tests.
   */
  public void resetHeading() {
    resetHeading(0.0);
  }

  /**
   * Returns an instant command that resets the robot's heading to face straight away from the
   * current alliance's driver wall ({@code 0 deg} on Blue, {@code 180 deg} on Red). Bind this to a
   * driver button (such as Back/Start) so the driver can re-zero field-oriented driving at any
   * time.
   *
   * @return instant command resetting heading for the active alliance
   */
  public Command resetHeadingCommand() {
    return Commands.runOnce(() -> resetHeading(UtilityFunctions.isRedAlliance() ? 180.0 : 0.0));
  }

  /**
   * Enables or disables fusing incoming vision measurements into the pose estimator. Use this to
   * temporarily ignore vision updates during pure-odometry tests or when troubleshooting cameras.
   *
   * @param accepting {@code true} to fuse vision measurements, {@code false} to ignore them
   */
  public void setAcceptingVisionMeasurements(boolean accepting) {
    this.acceptingVisionMeasurements = accepting;
  }

  /**
   * Fuses a {@link VisionMeasurement} into {@link SlipAwarePoseEstimator} if vision acceptance is
   * enabled. Called automatically by {@code OverVision}; call directly only if integrating a custom
   * vision pipeline.
   *
   * @param measurement timestamped AprilTag pose observation
   * @return {@code true} if the measurement passed gating and updated the pose estimate
   */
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

  /**
   * Returns the online-learned mounting bias for camera index {@code cameraId}. Used by {@code
   * OverVision} to publish learned offsets and helpful when checking camera mount calibration in
   * the pits.
   *
   * @param cameraId 0-based camera index assigned by {@code OverVision}
   * @return learned camera offset in robot coordinates
   */
  public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
    return odometry.getLearnedCameraOffset(cameraId);
  }

  /**
   * Sets the desired robot-relative chassis speeds for the current loop (cleared automatically
   * after {@link #flushOutputs()}). Call this every loop from your drive command or pass {@code
   * chassis::setTargetSpeeds} to PathPlanner or BLine.
   *
   * @param speeds desired robot-relative speeds (m/s, rad/s)
   */
  public void setTargetSpeeds(ChassisSpeeds speeds) {
    pendingSpeeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
  }

  /**
   * Requests wheel X-lock braking (45-degree defensive stance) for the current loop (self-expiring
   * next tick if not re-requested). Call inside a custom command when you want maximum resistance
   * against being pushed, or use {@link #holdXMode()} directly.
   */
  public void requestXMode() {
    pendingXMode = true;
  }

  /**
   * Layers a self-expiring {@link SpeedModifier} onto the current loop's target speeds without
   * requiring the chassis subsystem. Use this inside parallel helper commands (such as heading
   * locks, slow mode, or alignment nudges) that adjust the driver's translation or rotation on the
   * fly.
   *
   * @param modifier per-loop velocity modifier applied before dynamics limiting
   */
  public void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  /**
   * Sets the robot-frame pivot point (center of rotation) for the current loop only (reverts to
   * robot center automatically next tick). Use inside custom commands, or bind {@link
   * #pivotAround(Translation2d)} when swinging the robot around a bumper corner or intake.
   *
   * @param centerOfRotationMeters pivot point in the robot frame (+X forward, +Y left), in meters
   */
  public void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    pendingCenterOfRotation =
        Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
  }

  /**
   * Returns a non-requiring command that holds a fixed off-center pivot point while scheduled,
   * leaving normal driver driving active. Bind with {@code whileTrue(...)} to rotate around a
   * corner bumper, intake, or scoring arm tip to get around defenders or line up on a target.
   *
   * @param centerOfRotationMeters pivot offset in the robot frame (+X forward, +Y left), in meters
   * @return command asserting the pivot point every tick while running
   */
  public Command pivotAround(Translation2d centerOfRotationMeters) {
    Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationMeters));
  }

  /**
   * Returns a non-requiring command that dynamically updates the center of rotation from {@code
   * centerOfRotationSupplier} every tick while scheduled. Use this when the pivot point depends on
   * mechanism state (such as an extending arm) or changes based on stick direction (for example,
   * pivoting around whichever front corner faces a defender).
   *
   * @param centerOfRotationSupplier supplier returning the desired pivot offset in robot meters
   * @return command asserting the dynamic pivot point every tick while running
   */
  public Command pivotAround(Supplier<Translation2d> centerOfRotationSupplier) {
    Objects.requireNonNull(centerOfRotationSupplier, "centerOfRotationSupplier");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationSupplier.get()));
  }

  /**
   * Builds a 2D field-oriented dodge command with custom input suppliers and custom {@link
   * SwerveDodge.Config}. Use this when driving with a non-Xbox controller or overriding dodge
   * parameters per command; for standard Xbox drivers, prefer {@link #dodge(BooleanSupplier,
   * OverXboxController)}.
   *
   * @param holdButton supplier returning {@code true} while the dodge button stays held
   * @param fieldFlickSupplier alliance-aware 2D field-oriented flick stick vector in {@code [-1,
   *     1]^2}
   * @param rumbleOutput optional haptic feedback consumer in {@code [0, 1]} (nullable)
   * @param config dodge tuning parameters
   * @return dodge command (bind with {@code onTrue(...)})
   */
  public Command dodge(
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput,
      SwerveDodge.Config config) {
    return SwerveDodge.createCommand(this, holdButton, fieldFlickSupplier, rumbleOutput, config);
  }

  /**
   * Builds a 2D field-oriented dodge command using this chassis's configured {@link
   * SwerveDodge.Config} and custom input suppliers. Use this for custom joysticks when you still
   * want dashboard-tunable dodge parameters from the chassis.
   *
   * @param holdButton supplier returning {@code true} while the dodge button stays held
   * @param fieldFlickSupplier alliance-aware 2D field-oriented flick stick vector in {@code [-1,
   *     1]^2}
   * @param rumbleOutput optional haptic feedback consumer in {@code [0, 1]} (nullable)
   * @return dodge command (bind with {@code onTrue(...)})
   */
  public Command dodge(
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput) {
    return SwerveDodge.createCommand(
        this, holdButton, fieldFlickSupplier, rumbleOutput, dodgeConfig);
  }

  /**
   * Builds a 2D field-oriented dodge command wired to an {@link OverXboxController}'s right stick
   * and rumble motors using a custom {@link SwerveDodge.Config}. Use this when you want separate
   * dodge tuning profiles on different buttons.
   *
   * @param holdButton supplier returning {@code true} while the dodge button stays held
   * @param driver driver Xbox controller providing right-stick flick direction and rumble feedback
   * @param config custom dodge tuning parameters
   * @return dodge command (bind with {@code onTrue(...)})
   */
  public Command dodge(
      BooleanSupplier holdButton, OverXboxController driver, SwerveDodge.Config config) {
    Objects.requireNonNull(driver, "driver");
    return dodge(holdButton, driver::getFieldOrientedRightStick, driver::setRumble, config);
  }

  /**
   * Builds a 2D field-oriented dodge command wired to an {@link OverXboxController}'s right stick
   * and rumble motors using this chassis's dashboard-tunable dodge config. Bind to the driver's
   * dodge button (e.g. {@code driver.rightBumper().onTrue(chassis.dodge(driver.rightBumper(),
   * driver))}) so holding the button and flicking the right stick dodges around defenders.
   *
   * @param holdButton supplier returning {@code true} while the dodge button stays held
   * @param driver driver Xbox controller providing right-stick flick direction and rumble feedback
   * @return dodge command (bind with {@code onTrue(...)})
   */
  public Command dodge(BooleanSupplier holdButton, OverXboxController driver) {
    Objects.requireNonNull(driver, "driver");
    return dodge(holdButton, driver::getFieldOrientedRightStick, driver::setRumble, dodgeConfig);
  }

  /**
   * Returns a command requiring this chassis that continuously drives using field-relative velocity
   * suppliers (with automatic spin-skew lead compensation). Use this as the chassis default command
   * for teleop driving in {@code RobotContainer}.
   *
   * @param vxMps supplier for field-relative X velocity (+X away from blue wall), in m/s
   * @param vyMps supplier for field-relative Y velocity (+Y toward blue left), in m/s
   * @param omegaRadPerSec supplier for angular velocity (CCW positive), in rad/s
   * @return default-ready field-oriented drive command
   */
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

  /**
   * Returns a command requiring this chassis that locks all four wheels into an X pattern to resist
   * pushing. Bind with {@code whileTrue(...)} for defending a scoring spot or holding position
   * while shooting.
   *
   * @return command holding X-mode wheel lock while scheduled
   */
  public Command holdXMode() {
    return run(this::requestXMode);
  }

  /**
   * Returns a non-requiring command that locks chassis heading to {@code targetHeading} using the
   * physics-derived {@link HeadingController} while leaving driver translation active. Bind with
   * {@code whileTrue(...)} to snap to a field angle (such as a feeder station, intake wall, or
   * scoring angle) without losing left-stick driving.
   *
   * @param targetHeading supplier returning the desired field-relative heading
   * @return command overriding only angular velocity via a {@link SpeedModifier}
   */
  public Command aimAt(Supplier<Rotation2d> targetHeading) {
    return aimAt(targetHeading, () -> 0.0);
  }

  /**
   * Returns a non-requiring command that locks chassis heading to {@code targetHeading} with an
   * angular-rate feedforward while leaving driver translation active. Use this when tracking a
   * moving heading setpoint (for example, combining {@link TargetingWhileMoving#getFieldAimRate}
   * with a virtual target) to eliminate tracking lag.
   *
   * @param targetHeading supplier returning the desired field-relative heading
   * @param targetOmegaFeedforwardRadPerSec supplier returning target angular rate feedforward in
   *     rad/s
   * @return command overriding only angular velocity via a {@link SpeedModifier}
   */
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

  /**
   * Returns a non-requiring command that automatically points the front (+X) of the robot at a
   * field coordinate while leaving driver translation active, including velocity and acceleration
   * feedforward while strafing. Bind with {@code whileTrue(...)} to auto-aim a fixed shooter or
   * intake at a field target while driving.
   *
   * @param fieldTargetMeters supplier returning the target field position in meters (use {@code
   *     AllianceFlip.flipIfRed(...)} if alliance-dependent)
   * @return command continuously aiming the robot's front toward {@code fieldTargetMeters}
   */
  public Command aimAtPoint(Supplier<Translation2d> fieldTargetMeters) {
    return aimAtPoint(fieldTargetMeters, Rotation2d.kZero);
  }

  /**
   * Returns a non-requiring command that automatically points a specific face of the robot at a
   * field coordinate while leaving driver translation active. Pass {@code Rotation2d.kPi} to aim
   * the back of the robot (for example, a rear-mounted shooter or climber) at the target.
   *
   * @param fieldTargetMeters supplier returning the target field position in meters
   * @param robotFaceOffset heading offset added to the target bearing ({@code Rotation2d.kZero} =
   *     front, {@code Rotation2d.kPi} = back)
   * @return command continuously aiming the selected robot face toward {@code fieldTargetMeters}
   */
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

  /**
   * Returns a non-requiring command that scales the driver's requested translation speed by {@code
   * translationScale} while leaving rotation untouched. Bind with {@code whileTrue(...)} for a
   * precision slow-mode button (e.g. {@code 0.35}) when lining up to score or climb.
   *
   * @param translationScale multiplier applied to {@code desired.vxMetersPerSecond} and {@code
   *     desired.vyMetersPerSecond}
   * @return command scaling translation speed via a {@link SpeedModifier}
   */
  public Command scaleSpeed(double translationScale) {
    return Commands.run(
        () ->
            addSpeedModifier(
                (desired, state) -> {
                  desired.vxMetersPerSecond *= translationScale;
                  desired.vyMetersPerSecond *= translationScale;
                }));
  }

  /**
   * Computes the physics-derived heading control angular velocity (rad/s) for a target heading and
   * optional angular-rate feedforward. Use this inside custom {@link SpeedModifier}s or auto-align
   * commands that want the same zero-tuning heading feel as {@link #aimAt}.
   *
   * @param state fresh {@link ChassisState} for this loop
   * @param targetHeading desired field-relative robot heading
   * @param targetOmegaFeedforwardRadPerSec target angular-rate feedforward in rad/s
   * @return commanded chassis angular velocity in rad/s
   */
  public double calculateHeadingOmega(
      ChassisState state, Rotation2d targetHeading, double targetOmegaFeedforwardRadPerSec) {
    return calculateHeadingOmega(state, targetHeading, targetOmegaFeedforwardRadPerSec, 0.0);
  }

  /**
   * Computes the physics-derived heading control angular velocity (rad/s) with both first-order
   * rate and second-order acceleration feedforward. Use this inside custom {@link SpeedModifier}s
   * tracking rapidly curving targets.
   *
   * @param state fresh {@link ChassisState} for this loop
   * @param targetHeading desired field-relative robot heading
   * @param targetOmegaFeedforwardRadPerSec target angular-rate feedforward in rad/s
   * @param targetAlphaFeedforwardRadPerSec2 target angular-acceleration feedforward in rad/s^2
   * @return commanded chassis angular velocity in rad/s
   */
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

  /**
   * Computes the chassis angular velocity (rad/s) required to point the robot (with {@code
   * robotFaceOffset}) at {@code fieldTargetMeters}, automatically adding bearing-rate and
   * bearing-acceleration feedforward while moving. Use this inside custom {@link SpeedModifier}s or
   * combined drive-and-aim commands.
   *
   * @param state fresh {@link ChassisState} for this loop
   * @param fieldTargetMeters target field coordinates in meters
   * @param robotFaceOffset heading offset for which side of the robot aims at the target
   * @return commanded chassis angular velocity in rad/s
   */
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

  /**
   * Returns a WPILib SysId quasistatic characterization command that locks all wheels straight
   * forward and ramps drive voltage slowly. Bind temporarily to test buttons when characterizing
   * drivetrain {@code kS}, {@code kV}, and {@code kA}.
   *
   * @param direction forward or reverse ramp direction
   * @return SysId quasistatic routine command
   */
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

  /**
   * Returns a WPILib SysId dynamic characterization command that locks all wheels straight forward
   * and applies a step voltage. Bind temporarily alongside {@link #sysIdQuasistatic} when running
   * SysId characterization.
   *
   * @param direction forward or reverse step direction
   * @return SysId dynamic routine command
   */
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

  /**
   * Points all four modules straight forward ({@code 0 deg}) and applies open-loop {@code volts} to
   * every drive motor. Used internally by SysId routines and useful for bench wheel-spin checks.
   *
   * @param volts open-loop voltage applied to all four drive motors
   */
  public void sysIdVoltage(double volts) {
    io.setVoltageDriveStraight(volts);
  }

  /**
   * Reads batched CAN sensors, updates {@link SlipAwarePoseEstimator} and {@link
   * DrivetrainDynamics}, and persists the session carpet grip estimate on disable. Called
   * automatically each tick by the WPILib command scheduler.
   */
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

  /**
   * Resolves all speeds, {@link SpeedModifier}s, pivot overrides, and {@link DrivetrainDynamics}
   * constraints, sends commands to hardware, publishes telemetry, and clears per-loop intents.
   * Invoked automatically at the end of each tick by {@link OvertureLoop#run()}; call manually only
   * in tests or custom loops not using {@code OvertureLoop}.
   */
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
