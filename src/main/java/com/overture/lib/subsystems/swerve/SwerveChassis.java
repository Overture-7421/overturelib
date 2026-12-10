// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.ShotSolver;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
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
 *   <li>Update {@link SlipAwarePoseEstimator} and feed sensors into {@link
 *       com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics}.
 *   <li>Resolve this loop's desired speeds and self-expiring {@link SpeedModifier}s.
 *   <li>Step dynamics and send the resolved commands across {@link DrivetrainIO}.
 *   <li>Publish telemetry through {@link com.overture.lib.utils.Logging} and update connection
 *       alerts, then clear intents.
 * </ol>
 */
public class SwerveChassis extends SubsystemBase implements AutoCloseable {
  private static final double kFieldSkewLeadSeconds = 0.015;
  private static final double kAimMinSpeedMps = 0.12;
  private static final double kAimRangeFloorMeters = 0.50;

  private final ChassisControlLoop controlLoop;
  private final OvertureLoop overtureLoop;
  private final HeadingController headingController;
  private final SwerveDodge.Config dodgeConfig;
  private final Runnable flushHook = this::flushOutputs;
  private final SysIdRoutine sysIdRoutine;
  private final SysIdRoutine steerSysIdRoutine;

  /**
   * Constructs a {@code SwerveChassis} wired to real Phoenix 6 hardware via {@link
   * PhoenixDrivetrainIO}, initializes {@link SlipAwarePoseEstimator} and {@link
   * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics}, publishes dashboard tunables,
   * and registers its same-tick flush hook with {@link OvertureLoop}. Call {@code super(config)}
   * from your robot's {@code Chassis} subclass constructor.
   *
   * @param config complete declarative drivetrain configuration built via {@link
   *     SwerveChassisConfig#builder()}
   */
  public SwerveChassis(SwerveChassisConfig config) {
    this(
        config,
        new PhoenixDrivetrainIO(Objects.requireNonNull(config, "config")),
        Timer::getFPGATimestamp,
        RobotState::isEnabled,
        RobotState::isTeleop,
        OvertureLoop.defaultLoop(),
        true);
  }

  /**
   * Package-private constructor injecting hardware I/O, clock, and enabled state for unit tests
   * (without launching background HAL control {@code Notifier} threads).
   *
   * @param config complete drivetrain configuration
   * @param io drivetrain hardware seam
   * @param clockSeconds monotonic clock supplier in seconds
   * @param enabledSupplier robot-enabled status supplier
   */
  SwerveChassis(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    this(config, io, clockSeconds, enabledSupplier, () -> true, OvertureLoop.defaultLoop(), false);
  }

  /**
   * Package-private constructor injecting an isolated {@link OvertureLoop} instance alongside I/O,
   * clock, and enabled state so orchestration tests never share static post-flush hooks.
   *
   * @param config complete drivetrain configuration
   * @param io drivetrain hardware seam
   * @param clockSeconds monotonic clock supplier in seconds
   * @param enabledSupplier robot-enabled status supplier
   * @param overtureLoop isolated loop instance owning post-flush hooks
   */
  SwerveChassis(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      OvertureLoop overtureLoop) {
    this(config, io, clockSeconds, enabledSupplier, () -> true, overtureLoop, false);
  }

  /** Package-private test constructor additionally injecting teleop mode status. */
  SwerveChassis(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      BooleanSupplier teleopSupplier,
      OvertureLoop overtureLoop) {
    this(config, io, clockSeconds, enabledSupplier, teleopSupplier, overtureLoop, false);
  }

  /** Internal constructor shared by production and test entry points. */
  private SwerveChassis(
      SwerveChassisConfig config,
      DrivetrainIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      BooleanSupplier teleopSupplier,
      OvertureLoop overtureLoop,
      boolean startHighRateLoop) {
    Objects.requireNonNull(config, "config");
    this.headingController = config.headingController;
    this.dodgeConfig = config.dodgeConfig;
    this.overtureLoop = Objects.requireNonNull(overtureLoop, "overtureLoop");
    this.controlLoop =
        new ChassisControlLoop(
            config,
            Objects.requireNonNull(io, "io"),
            Objects.requireNonNull(clockSeconds, "clockSeconds"),
            Objects.requireNonNull(enabledSupplier, "enabledSupplier"),
            Objects.requireNonNull(teleopSupplier, "teleopSupplier"),
            startHighRateLoop);
    this.sysIdRoutine = controlLoop.createDriveSysIdRoutine(this);
    this.steerSysIdRoutine = controlLoop.createSteerSysIdRoutine(this);
    controlLoop.publishTunables(this, dodgeConfig);
    this.overtureLoop.registerHook(flushHook);
  }

  /**
   * Unregisters this chassis's post-scheduler flush hook from {@link OvertureLoop}. Call in unit
   * test teardown or when disposing of a temporary chassis instance.
   */
  @Override
  public void close() {
    overtureLoop.unregisterHook(flushHook);
    controlLoop.close();
  }

  /**
   * Returns the latest fused field-relative robot pose from {@link SlipAwarePoseEstimator}. Pass
   * this to path followers (PathPlanner/BLine), shooter range math, auto-align commands, or
   * field-zone triggers.
   *
   * @return estimated field pose of the robot center (meters, radians)
   */
  public Pose2d getEstimatedPose() {
    return controlLoop.getPose();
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
    return ChassisFrameMath.fieldPoseOf(controlLoop.getPose(), pointInRobotMeters);
  }

  /**
   * Samples the pose history at a past FPGA/monotonic timestamp by interpolating between recent
   * snapshots. Use this to look up where the robot was when a delayed camera or sensor sample was
   * captured.
   *
   * @param timestampSeconds past timestamp in seconds
   * @return interpolated pose at {@code timestampSeconds}, or {@link Optional#empty()} if no
   *     odometry history has been recorded yet
   */
  public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
    return controlLoop.samplePoseAt(timestampSeconds);
  }

  /**
   * Returns the latest measured robot-relative chassis velocities computed from wheel encoders and
   * kinematics. Pass this to path followers, {@link ShotSolver}, or speed-gated commands.
   *
   * @return measured robot-relative velocities (m/s, rad/s)
   */
  public ChassisSpeeds getCurrentSpeeds() {
    return controlLoop.getSpeeds();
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
    return toPointSpeeds(controlLoop.getSpeeds(), pointInRobotMeters);
  }

  /**
   * Returns the active robot-frame center of rotation from the most recent flushed tick ({@link
   * Translation2d#kZero} during normal driving). Use this in telemetry or custom commands that need
   * to know whether the robot is currently pivoting around an offset point.
   *
   * @return active center of rotation in robot coordinates (meters)
   */
  public Translation2d getCenterOfRotation() {
    return controlLoop.getCenterOfRotation();
  }

  /**
   * Converts velocities specified at an off-center pivot point into equivalent velocities at the
   * chassis center. Used internally when {@link #setCenterOfRotation(Translation2d)} is active, and
   * useful for custom pivot-point math.
   *
   * @param pointSpeeds desired velocities at {@code centerOfRotationMeters}
   * @param centerOfRotationMeters pivot offset in the robot frame (+X forward, +Y left), in meters
   * @return equivalent velocities at the chassis center
   */
  public static ChassisSpeeds toChassisCenterSpeeds(
      ChassisSpeeds pointSpeeds, Translation2d centerOfRotationMeters) {
    return ChassisFrameMath.toChassisCenterSpeeds(pointSpeeds, centerOfRotationMeters);
  }

  /**
   * Converts chassis-center velocities into the velocity of a specific point on the robot. Use this
   * to calculate the linear speed of a mounted mechanism or bumper corner during rotation.
   *
   * @param centerSpeeds velocities at the chassis center
   * @param pointInRobotMeters point offset in the robot frame (+X forward, +Y left), in meters
   * @return equivalent velocities at {@code pointInRobotMeters}
   */
  public static ChassisSpeeds toPointSpeeds(
      ChassisSpeeds centerSpeeds, Translation2d pointInRobotMeters) {
    return ChassisFrameMath.toPointSpeeds(centerSpeeds, pointInRobotMeters);
  }

  /**
   * Returns the latest measured robot-relative chassis accelerations differentiated over the actual
   * loop period. Convert with {@link ChassisAccels#fromRobotRelativeAccels} when feeding field
   * acceleration into {@link ShotSolver}.
   *
   * @return measured robot-relative chassis accelerations (m/s^2, rad/s^2)
   */
  public ChassisAccels getCurrentAccels() {
    return controlLoop.getAccels();
  }

  /**
   * Returns the raw latency-compensated gyro heading from the Pigeon 2. Prefer {@code
   * getEstimatedPose().getRotation()} for field-relative aiming or vision-corrected heading; use
   * this when inspecting raw IMU yaw directly.
   *
   * @return raw gyro yaw angle
   */
  public Rotation2d getRotation2d() {
    return controlLoop.getGyroYaw();
  }

  /**
   * Converts field-relative speeds into robot-relative speeds using a small angular lead ({@code 15
   * ms}) to cancel spin skew while turning and strafing simultaneously. Call this inside custom
   * field-oriented teleop or auto-align commands before calling {@link
   * #setTargetSpeeds(ChassisSpeeds)}.
   *
   * @param fieldSpeeds desired field-relative velocities (m/s, rad/s)
   * @return skew-compensated robot-relative velocities
   */
  public ChassisSpeeds fieldToRobotRelative(ChassisSpeeds fieldSpeeds) {
    return ChassisFrameMath.fieldToRobotRelative(
        fieldSpeeds,
        controlLoop.getPose().getRotation(),
        controlLoop.getGyroOmegaRadPerSec(),
        kFieldSkewLeadSeconds);
  }

  /**
   * Returns the theoretical maximum linear wheel speed (m/s) derived from the drive motor, gear
   * ratio, and wheel diameter. Use this to scale normalized {@code [-1, 1]} joystick axes into
   * physical m/s commands.
   *
   * @return maximum module linear speed in meters per second
   */
  public double getMaxModuleSpeed() {
    return controlLoop.getProfile().maxModuleSpeedMetersPerSec();
  }

  /**
   * Returns the immutable physical {@link ChassisProfile} built from this chassis's configuration.
   * Use this when other commands or helpers need CAD geometry, mass, or speed limits without
   * duplicating constants.
   *
   * @return physical drivetrain profile
   */
  public ChassisProfile getProfile() {
    return controlLoop.getProfile();
  }

  /**
   * Returns whether the drivetrain recently experienced an impact exceeding the collision
   * threshold. Use this to pause delicate scoring actions or trigger driver feedback after being
   * hit by a defender.
   *
   * @return {@code true} while a recent collision hold window is active
   */
  public boolean isColliding() {
    return controlLoop.isColliding();
  }

  /**
   * Returns the live online-adapted tire-carpet coefficient of friction ({@code mu}). Use this for
   * diagnostics or verifying whether the robot detected slick vs. grippy carpet during practice.
   *
   * @return estimated carpet friction coefficient {@code mu}
   */
  public double getEstimatedGripMu() {
    return controlLoop.getEstimatedMu();
  }

  /**
   * Resets the online carpet grip estimate back to the profile default and clears the persisted
   * value in {@link edu.wpi.first.wpilibj.Preferences}. Call this (or toggle {@code
   * /Swerve/Chassis/Dynamics/ResetGrip} on the dashboard) when swapping to brand-new wheels or
   * moving to a very different floor surface.
   */
  public void resetEstimatedGrip() {
    controlLoop.resetEstimatedGrip();
  }

  /**
   * Returns the live estimated battery internal resistance in ohms. Use this for pit diagnostics or
   * spotting a worn-out battery during practice.
   *
   * @return estimated battery internal resistance, in ohms
   */
  public double getEstimatedBatteryResistanceOhm() {
    return controlLoop.getEstimatedBatteryResistanceOhm();
  }

  /**
   * Returns the current safe total drivetrain supply-current budget in amps computed by the
   * brownout-prevention model. Use this for power telemetry or checking if battery sag is currently
   * limiting acceleration.
   *
   * @return current allowed total drivetrain supply current, in amps
   */
  public double getCurrentDrivetrainBudgetAmps() {
    return controlLoop.getCurrentBudgetA();
  }

  /**
   * Places the robot's pose estimator at a known field pose while keeping learned camera offsets.
   * Pass {@code chassis::resetPose} to path followers (PathPlanner/BLine) at the start of
   * autonomous when placing the robot at a known starting pose.
   *
   * @param pose known robot pose on the field
   */
  public void resetPose(Pose2d pose) {
    controlLoop.resetPose(pose);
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
    controlLoop.resetHeading(angleDegrees);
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
    return ChassisCommands.resetHeadingCommand(this);
  }

  /**
   * Enables or disables fusing incoming vision measurements into the pose estimator. Use this to
   * temporarily ignore vision updates during pure-odometry tests or when troubleshooting cameras.
   *
   * @param accepting {@code true} to fuse vision measurements, {@code false} to ignore them
   */
  public void setAcceptingVisionMeasurements(boolean accepting) {
    controlLoop.setAcceptingVisionMeasurements(accepting);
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
    return controlLoop.addVisionMeasurement(measurement);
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
    return controlLoop.getLearnedCameraOffset(cameraId);
  }

  /**
   * Sets the desired robot-relative chassis velocities for the current loop (cleared automatically
   * after {@link #flushOutputs()}). Call this every loop from your drive command or pass {@code
   * chassis::setTargetSpeeds} to PathPlanner or BLine.
   *
   * @param speeds desired robot-relative velocities (m/s, rad/s)
   */
  public void setTargetSpeeds(ChassisSpeeds speeds) {
    controlLoop.setTargetSpeeds(speeds);
  }

  /**
   * Sets desired robot-relative chassis velocities alongside explicit robot-relative force
   * feedforward (whole-chassis wrench or per-wheel forces from PathPlanner/Choreo) for the current
   * loop. Use this with trajectory followers or point-to-point controllers to sharpen acceleration
   * tracking while keeping traction and battery limiting active.
   *
   * @param speeds desired robot-relative velocities (m/s, rad/s)
   * @param forces robot-relative chassis or per-wheel force feedforward (Newtons / N*m)
   */
  public void setTargetSpeeds(ChassisSpeeds speeds, ChassisForces forces) {
    controlLoop.setTargetSpeeds(speeds, forces);
  }

  /**
   * Requests wheel X-lock braking (45-degree defensive stance) for the current loop (self-expiring
   * next tick if not re-requested). Call inside a custom command when you want maximum resistance
   * against being pushed, or use {@link #holdXMode()} directly.
   */
  public void requestXMode() {
    controlLoop.requestXMode();
  }

  /**
   * Sets the disabled-mode neutral policy ({@link CoastRequest#AUTOMATIC}, {@link
   * CoastRequest#ALWAYS_BRAKE}, or {@link CoastRequest#ALWAYS_COAST}). Use this to bind a pit-mode
   * coast toggle or keep Brake locked on slopes; enabled control always forces Brake mode.
   *
   * @param request desired disabled neutral-mode policy
   */
  public void setCoastRequest(CoastRequest request) {
    controlLoop.setCoastRequest(request);
  }

  /**
   * Returns the currently active disabled-mode {@link CoastRequest}. Use this for dashboard status
   * indicators or operator switches.
   *
   * @return active coast policy request
   */
  public CoastRequest getCoastRequest() {
    return controlLoop.getCoastRequest();
  }

  /**
   * Returns whether swerve motors are currently commanded to Coast mode (always {@code false} while
   * enabled). Use this in telemetry or tests verifying disabled auto-coast behavior.
   *
   * @return {@code true} when motors are in Coast mode, {@code false} in Brake mode
   */
  public boolean isCoasting() {
    return controlLoop.isCoasting();
  }

  /**
   * Returns the whole-robot {@link EnergyBudget} owned by this chassis. Use this to register
   * priority-tiered mechanism consumers (such as a shooter or intake) or inspect live main-breaker
   * thermal heat.
   *
   * @return whole-robot energy and breaker budget coordinator
   */
  public EnergyBudget getEnergyBudget() {
    return controlLoop.getEnergyBudget();
  }

  /**
   * Reports a non-drivetrain mechanism's live supply current draw (in amps) to {@link
   * EnergyBudget}. Call once per loop from mechanism subsystems when no {@code PowerDistribution}
   * is configured on the chassis.
   *
   * @param subsystemName unique mechanism name (for example {@code "Shooter"})
   * @param supplyCurrentAmps current supply draw in amps
   */
  public void reportCurrentUsage(String subsystemName, double supplyCurrentAmps) {
    controlLoop.reportCurrentUsage(subsystemName, supplyCurrentAmps);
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
    controlLoop.addSpeedModifier(modifier);
  }

  /**
   * Sets the robot-frame pivot point (center of rotation) for the current loop only (reverts to
   * robot center automatically next tick). Use inside custom commands, or bind {@link
   * #pivotAround(Translation2d)} when swinging the robot around a bumper corner or intake.
   *
   * @param centerOfRotationMeters pivot point in the robot frame (+X forward, +Y left), in meters
   */
  public void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    controlLoop.setCenterOfRotation(centerOfRotationMeters);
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
    return ChassisCommands.pivotAround(this, centerOfRotationMeters);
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
    return ChassisCommands.pivotAround(this, centerOfRotationSupplier);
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
    return ChassisCommands.driveFieldRelative(this, vxMps, vyMps, omegaRadPerSec);
  }

  /**
   * Returns a command requiring this chassis that locks all four wheels into an X pattern to resist
   * pushing. Bind with {@code whileTrue(...)} for defending a scoring spot or holding position
   * while shooting.
   *
   * @return command holding X-mode wheel lock while scheduled
   */
  public Command holdXMode() {
    return ChassisCommands.holdXMode(this);
  }

  /**
   * Returns a command requiring this chassis that executes {@code controller} at high rate (default
   * 100 Hz) inside the inner swerve control loop against fresh 200/250 Hz odometry poses. Use this
   * to run custom trajectory followers (such as PathPlanner, Choreo, or BLine high-rate feedback)
   * at 100 Hz while keeping traction, battery, and {@link SpeedModifier} protections active.
   *
   * @param controller thread-safe high-rate pose/velocity controller
   * @return command running {@code controller} on the inner control loop while scheduled
   */
  public Command followHighRate(HighRateChassisController controller) {
    Objects.requireNonNull(controller, "controller");
    return startEnd(
        () -> controlLoop.setHighRateController(controller),
        () -> controlLoop.setHighRateController(null));
  }

  /**
   * Package-private hook allowing {@link DriveToPoseCommand} and tests to register an active
   * high-rate inner controller without wrapping an extra command layer.
   *
   * @param controller high-rate controller callback, or {@code null} to clear
   */
  void setHighRateController(HighRateChassisController controller) {
    controlLoop.setHighRateController(controller);
  }

  /** Package-private deterministic single-step trigger for high-rate unit tests. */
  void stepHighRateTick() {
    controlLoop.stepHighRateTick();
  }

  /**
   * Returns a profiled point-to-point command driving smoothly to {@code targetPose} using
   * zero-tuning constraints derived from this chassis's {@link ChassisProfile}. Bind with {@code
   * whileTrue(...)} for auto-align or chain {@code .untilAtGoal()} in autonomous sequences.
   *
   * @param targetPose supplier returning the desired field-relative goal pose
   * @return profiled point-to-point pose controller command
   */
  public DriveToPoseCommand driveToPose(Supplier<Pose2d> targetPose) {
    return new DriveToPoseCommand(this, targetPose);
  }

  /**
   * Returns a profiled point-to-point command driving smoothly to {@code targetPose} under custom
   * {@link DriveToPoseCommand.Constraints}. Use this when you need tighter tolerances or a lower
   * approach speed than the profile default.
   *
   * @param targetPose supplier returning the desired field-relative goal pose
   * @param constraints motion speed, acceleration, gain, and tolerance limits
   * @return profiled point-to-point pose controller command
   */
  public DriveToPoseCommand driveToPose(
      Supplier<Pose2d> targetPose, DriveToPoseCommand.Constraints constraints) {
    return new DriveToPoseCommand(this, targetPose, ChassisSpeeds::new, constraints);
  }

  /**
   * Returns a profiled point-to-point command driving to a stationary or moving {@code targetPose}
   * with field-relative velocity feedforward. Use this when handing off smoothly from a trajectory
   * or tracking a moving reference pose.
   *
   * @param targetPose supplier returning the desired field-relative goal pose
   * @param targetVelocityFf supplier returning field-relative target velocity feedforward (m/s,
   *     rad/s)
   * @param constraints motion speed, acceleration, gain, and tolerance limits
   * @return profiled point-to-point pose controller command
   */
  public DriveToPoseCommand driveToPose(
      Supplier<Pose2d> targetPose,
      Supplier<ChassisSpeeds> targetVelocityFf,
      DriveToPoseCommand.Constraints constraints) {
    return new DriveToPoseCommand(this, targetPose, targetVelocityFf, constraints);
  }

  /**
   * Returns a deprecated compatibility wrapper for teleop gyro yaw-rate damping.
   *
   * @deprecated Gyro yaw-rate damping is now enabled automatically at 100 Hz inside {@link
   *     SwerveChassis} during teleop. Configure or disable it via {@link
   *     SwerveChassisConfig.Builder#yawRateDamping(HeadingHoldMath.Config)} or {@link
   *     SwerveChassisConfig.Builder#disableYawRateDamping()} and remove {@code maintainHeading}
   *     bindings from robot code.
   * @param rotationInput supplier returning the driver's rotation stick or omega input
   * @return non-requiring compatibility command
   */
  @Deprecated
  public MaintainHeadingCommand maintainHeading(DoubleSupplier rotationInput) {
    return new MaintainHeadingCommand(this, rotationInput);
  }

  /**
   * Returns a deprecated gyro yaw-rate damping command with custom deadband, gain, and saturation
   * limits.
   *
   * @deprecated Configure custom parameters via {@link
   *     SwerveChassisConfig.Builder#yawRateDamping(HeadingHoldMath.Config)} instead.
   * @param rotationInput supplier returning the driver's rotation stick or omega input
   * @param config deadband, damping gain, and saturation configuration
   * @return non-requiring compatibility command
   */
  @Deprecated
  public MaintainHeadingCommand maintainHeading(
      DoubleSupplier rotationInput, HeadingHoldMath.Config config) {
    return new MaintainHeadingCommand(this, rotationInput, config);
  }

  /**
   * Returns a non-requiring corridor-assist command that centers the robot on the nearest capturing
   * {@link FieldCorridor}, snaps heading to the passage axis, and applies the corridor's speed cap
   * while keeping driver forward/reverse control active. Bind with {@code whileTrue(...)} or run
   * continuously during teleop to cross narrow lanes or trenches cleanly.
   *
   * @param corridors one or more field corridors to assist through
   * @return non-requiring corridor-assist command
   */
  public CorridorAssistCommand corridorAssist(FieldCorridor... corridors) {
    return new CorridorAssistCommand(this, java.util.List.of(corridors));
  }

  /**
   * Returns a non-requiring corridor-assist command for a list of {@link FieldCorridor}s using
   * default centering gains. Use this when passing a pre-built list of field-symmetric corridors.
   *
   * @param corridors field corridors to assist through
   * @return non-requiring corridor-assist command
   */
  public CorridorAssistCommand corridorAssist(java.util.List<FieldCorridor> corridors) {
    return new CorridorAssistCommand(this, corridors);
  }

  /**
   * Returns a non-requiring corridor-assist command with custom lateral centering gains. Use this
   * when tuning how firmly the robot centers inside narrow passages.
   *
   * @param corridors field corridors to assist through
   * @param config lateral centering gain and speed cap
   * @return non-requiring corridor-assist command
   */
  public CorridorAssistCommand corridorAssist(
      java.util.List<FieldCorridor> corridors, CorridorAssistCommand.Config config) {
    return new CorridorAssistCommand(this, corridors, config);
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
   * moving heading setpoint (for example, combining {@link
   * com.overture.lib.math.AimRateMath#fieldAimRate} with a virtual target) to eliminate tracking
   * lag.
   *
   * @param targetHeading supplier returning the desired field-relative heading
   * @param targetOmegaFeedforwardRadPerSec supplier returning target angular rate feedforward in
   *     rad/s
   * @return command overriding only angular velocity via a {@link SpeedModifier}
   */
  public Command aimAt(
      Supplier<Rotation2d> targetHeading, DoubleSupplier targetOmegaFeedforwardRadPerSec) {
    return ChassisCommands.aimAt(this, targetHeading, targetOmegaFeedforwardRadPerSec);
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
    return ChassisCommands.aimAtPoint(this, fieldTargetMeters, robotFaceOffset);
  }

  /**
   * Returns a non-requiring shoot-on-the-move aiming command backed by {@link ShotSolver} with full
   * driver translation active. Bind with {@code whileTrue(...)} to aim continuously at a virtual
   * compensated target while reading {@code getLatestSolution()} for flywheel/hood lookup and
   * {@code isWithinMissRadius(...)} for shot readiness.
   *
   * @param solver configured shoot-on-the-move solver
   * @param fieldTargetMeters supplier returning the stationary field target coordinate, in meters
   * @return non-requiring moving-target aiming command
   */
  public AimAtMovingTargetCommand aimAtMovingTarget(
      ShotSolver solver, Supplier<Translation2d> fieldTargetMeters) {
    return new AimAtMovingTargetCommand(this, solver, fieldTargetMeters);
  }

  /**
   * Returns a non-requiring shoot-on-the-move aiming command backed by {@link ShotSolver} that also
   * scales driver translation by {@code translationScale}. Use this when slowing the robot slightly
   * while holding the launch button.
   *
   * @param solver configured shoot-on-the-move solver
   * @param fieldTargetMeters supplier returning the stationary field target coordinate, in meters
   * @param translationScale multiplier applied to robot-frame X/Y velocity while aiming
   * @return non-requiring moving-target aiming command
   */
  public AimAtMovingTargetCommand aimAtMovingTarget(
      ShotSolver solver, Supplier<Translation2d> fieldTargetMeters, double translationScale) {
    return new AimAtMovingTargetCommand(this, solver, fieldTargetMeters, translationScale);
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
    return ChassisCommands.scaleSpeed(this, translationScale);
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

  /** Returns whether built-in 100 Hz teleop gyro yaw-rate damping is enabled in config. */
  boolean isBuiltInYawRateDampingEnabled() {
    return controlLoop.yawRateDamper().isEnabled();
  }

  /** Returns whether built-in teleop gyro yaw-rate damping was armed on the last control step. */
  boolean isYawRateDampingActive() {
    return controlLoop.yawRateDamper().isActive();
  }

  /** Returns the corrective angular velocity commanded by built-in yaw-rate damping, in rad/s. */
  double getLastYawRateDampingOmegaRadPerSec() {
    return controlLoop.yawRateDamper().getLastOmegaRadPerSec();
  }

  /**
   * Returns measured chassis yaw rate in rad/s from the IMU gyro, falling back to wheel-kinematics
   * omega when gyro angular velocity is unavailable.
   */
  double measuredYawRateRadPerSec(ChassisState state) {
    double gyroOmega = controlLoop.getGyroOmegaRadPerSec();
    return Double.isFinite(gyroOmega) ? gyroOmega : state.measuredSpeeds().omegaRadiansPerSecond;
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
    return headingController.calculate(
        state,
        measuredYawRateRadPerSec(state),
        targetHeading,
        targetOmegaFeedforwardRadPerSec,
        targetAlphaFeedforwardRadPerSec2,
        controlLoop.getEstimatedMu());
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
    AimMath.AimTarget target =
        AimMath.computeAimPoint(
            state.pose(),
            state.measuredSpeeds(),
            fieldTargetMeters,
            robotFaceOffset,
            kAimMinSpeedMps,
            kAimRangeFloorMeters);
    if (!target.valid()) {
      return 0.0;
    }
    return calculateHeadingOmega(
        state, target.targetHeading(), target.omegaFfRadPerSec(), target.alphaFfRadPerSec2());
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
    return ChassisCommands.wrapSysIdCommand(
        this, controlLoop::setCharacterizing, sysIdRoutine.quasistatic(direction));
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
    return ChassisCommands.wrapSysIdCommand(
        this, controlLoop::setCharacterizing, sysIdRoutine.dynamic(direction));
  }

  /**
   * Returns a defensive copy of the latest measured module positions (FL, FR, BL, BR). Use this in
   * wheel-radius characterization or custom diagnostics.
   *
   * @return 4-element array of measured wheel distances and steer angles
   */
  public edu.wpi.first.math.kinematics.SwerveModulePosition[] getModulePositions() {
    return controlLoop.getModulePositionsCopy();
  }

  /**
   * Attaches an {@link InputRecorder} to capture per-loop drivetrain sensor inputs and vision
   * measurements for deterministic offline replay, or passes {@code null} to stop recording. Use
   * this when debugging rare on-field vision or slip edge cases offline in JUnit.
   *
   * @param recorder recorder instance, or {@code null} to detach
   */
  public void setInputRecorder(InputRecorder recorder) {
    controlLoop.setInputRecorder(recorder);
  }

  /**
   * Deterministically replays a sequence of recorded {@link InputFrame}s through a fresh {@code
   * SwerveChassis} without physical or simulated CAN hardware, returning the sequence of fused
   * robot poses. Use this in JUnit tests to reproduce match pose-estimation behavior offline.
   *
   * @param config drivetrain configuration matching the recorded robot
   * @param frames chronological recorded input frames
   * @return replayed fused poses (one per input frame)
   */
  public static java.util.List<Pose2d> replay(
      SwerveChassisConfig config, java.util.List<InputFrame> frames) {
    return ReplayDrivetrainIO.runReplay(config, frames, null);
  }

  /**
   * Deterministically replays recorded {@link InputFrame}s through a fresh {@code SwerveChassis},
   * invoking {@code perTickHook} on each tick for custom assertions or control experiments.
   *
   * @param config drivetrain configuration matching the recorded robot
   * @param frames chronological recorded input frames
   * @param perTickHook optional callback invoked each tick after sensor and vision fusion
   * @return replayed fused poses (one per input frame)
   */
  public static java.util.List<Pose2d> replay(
      SwerveChassisConfig config,
      java.util.List<InputFrame> frames,
      java.util.function.Consumer<SwerveChassis> perTickHook) {
    return ReplayDrivetrainIO.runReplay(config, frames, perTickHook);
  }

  /**
   * Registers a disabled-mode {@link StartPoseAlert} comparing the chassis's live pose against the
   * selected autonomous routine's expected starting pose. Call once in {@code RobotContainer} so
   * field crew immediately sees a Driver Station alert (and optional LED trigger via {@code
   * isMismatchActive()}) if the robot is placed off-mark before autonomous.
   *
   * @param expectedStartPose supplier returning the expected starting field pose (may return {@code
   *     null} when no routine is selected)
   * @param positionToleranceMeters maximum allowed translation disagreement, in meters
   * @param headingTolerance maximum allowed wrapped heading disagreement
   * @return managed {@link StartPoseAlert} polled automatically during {@link #periodic()}
   */
  public StartPoseAlert startPoseAlert(
      Supplier<Pose2d> expectedStartPose,
      double positionToleranceMeters,
      Rotation2d headingTolerance) {
    return controlLoop.registerStartPoseAlert(
        expectedStartPose, positionToleranceMeters, headingTolerance);
  }

  /**
   * Returns a one-button in-place wheel-radius characterization command spinning at the default
   * {@code 1.0 rad/s} and publishing the measured wheel radius under {@code
   * /Swerve/Characterization/}. Bind temporarily in test/pit mode to measure tire tread wear.
   *
   * @return wheel-radius characterization command
   */
  public WheelRadiusCharacterizationCommand wheelRadiusCharacterization() {
    return new WheelRadiusCharacterizationCommand(this);
  }

  /**
   * Returns an in-place wheel-radius characterization command spinning at {@code maxOmegaRadPerSec}
   * (positive = CCW, negative = CW). Use this when testing both spin directions to verify
   * consistent radius measurements.
   *
   * @param maxOmegaRadPerSec target steady angular velocity, in rad/s
   * @return wheel-radius characterization command
   */
  public WheelRadiusCharacterizationCommand wheelRadiusCharacterization(double maxOmegaRadPerSec) {
    return new WheelRadiusCharacterizationCommand(this, maxOmegaRadPerSec);
  }

  /**
   * Returns a WPILib SysId quasistatic characterization command for all four steer motors. Bind
   * temporarily when characterizing azimuth {@code kS}, {@code kV}, and {@code kA}.
   *
   * @param direction forward or reverse ramp direction
   * @return steer SysId quasistatic command
   */
  public Command steerSysIdQuasistatic(SysIdRoutine.Direction direction) {
    return ChassisCommands.wrapSteerSysIdCommand(
        this, controlLoop::setCharacterizing, steerSysIdRoutine.quasistatic(direction));
  }

  /**
   * Returns a WPILib SysId dynamic characterization command for all four steer motors. Bind
   * temporarily alongside {@link #steerSysIdQuasistatic} when characterizing steer gains.
   *
   * @param direction forward or reverse step direction
   * @return steer SysId dynamic command
   */
  public Command steerSysIdDynamic(SysIdRoutine.Direction direction) {
    return ChassisCommands.wrapSteerSysIdCommand(
        this, controlLoop::setCharacterizing, steerSysIdRoutine.dynamic(direction));
  }

  /**
   * Applies open-loop {@code volts} to all four steer motors while holding drive motors at idle
   * brake. Used internally by steer SysId routines and bench azimuth checks.
   *
   * @param volts open-loop voltage applied to all four steer motors
   */
  public void steerSysIdVoltage(double volts) {
    controlLoop.applyTurnSysIdVoltage(volts);
  }

  /**
   * Points all four modules straight forward ({@code 0 deg}) and applies open-loop {@code volts} to
   * every drive motor. Used internally by SysId routines and useful for bench wheel-spin checks.
   *
   * @param volts open-loop voltage applied to all four drive motors
   */
  public void sysIdVoltage(double volts) {
    controlLoop.applyDriveSysIdVoltage(volts);
  }

  /**
   * Reads batched CAN sensors, updates {@link SlipAwarePoseEstimator} and {@link
   * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics}, and persists the session
   * carpet grip estimate on disable. Called automatically each tick by the WPILib command
   * scheduler.
   */
  @Override
  public void periodic() {
    controlLoop.runPeriodic();
  }

  /**
   * Resolves all speeds, {@link SpeedModifier}s, pivot overrides, and {@link
   * com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics} constraints, sends commands to
   * hardware, publishes telemetry, and clears per-loop intents. Invoked automatically at the end of
   * each tick by {@link OvertureLoop#run()}; call manually only in tests or custom loops not using
   * {@code OvertureLoop}.
   */
  public void flushOutputs() {
    controlLoop.flushOutputs();
  }
}
