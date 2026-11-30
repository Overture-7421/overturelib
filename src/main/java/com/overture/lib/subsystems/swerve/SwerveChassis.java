// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import java.util.Optional;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

/** A swerve drivetrain. Concrete robots extend this and supply the modules and kinematics. */
public abstract class SwerveChassis extends SwerveBase {
  private Pose2d latestPose = new Pose2d();

  private ChassisVelocities desiredSpeeds = new ChassisVelocities();
  private double lastPeriodicTimestamp = Timer.getMonotonicTimestamp();
  private ChassisVelocities currentSpeeds = new ChassisVelocities();
  private ChassisVelocities lastSpeeds = new ChassisVelocities();
  private ChassisAccels currentAccels = new ChassisAccels();

  // Reused every loop for the TargetStates log, in front-left, front-right, back-left, back-right
  // order like every other list of four.
  private final SwerveModuleVelocity[] targetStates = new SwerveModuleVelocity[4];

  // Thresholds are a starting point, not a tuned value: 1.3 means the fastest
  // module may read 30%
  // above the slowest before anyone is accused, and below 0.3 m/s of translation
  // there is not
  // enough motion for the ratio to mean anything.
  private final SkidDetector skidDetector = new SkidDetector(1.3, 0.3);
  private SkidDetector.Result skidResult = SkidDetector.Result.none();

  // 1.5 g is above what a swerve pulls on its own and below the Pigeon 2 rail at
  // 2 g. Held for a
  // quarter second, because a hit is over in a loop or two and nothing downstream
  // samples that
  // fast.
  private final CollisionDetector collisionDetector = new CollisionDetector(1.5, 0.25);

  private Optional<SpeedsHelper> speedsHelper = Optional.empty();
  private boolean acceptingVisionMeasurements = false;
  private boolean xModeEnabled = false;
  private boolean warnedMissingImuAcceleration = false;

  private boolean characterizing = false;

  private final SysIdRoutine sysIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(),
          new SysIdRoutine.Mechanism(
              driveVoltage -> sysIdVoltage(driveVoltage.in(Volts)),
              log -> {
                log.motor("frontRight")
                    .voltage(Volts.of(getFrontRightModule().getVoltageDrive()))
                    .linearPosition(Meters.of(getFrontRightModule().getPosition().distance))
                    .linearVelocity(MetersPerSecond.of(getFrontRightModule().getState().velocity));
                log.motor("frontLeft")
                    .voltage(Volts.of(getFrontLeftModule().getVoltageDrive()))
                    .linearPosition(Meters.of(getFrontLeftModule().getPosition().distance))
                    .linearVelocity(MetersPerSecond.of(getFrontLeftModule().getState().velocity));
                log.motor("backRight")
                    .voltage(Volts.of(getBackRightModule().getVoltageDrive()))
                    .linearPosition(Meters.of(getBackRightModule().getPosition().distance))
                    .linearVelocity(MetersPerSecond.of(getBackRightModule().getState().velocity));
                log.motor("backLeft")
                    .voltage(Volts.of(getBackLeftModule().getVoltageDrive()))
                    .linearPosition(Meters.of(getBackLeftModule().getPosition().distance))
                    .linearVelocity(MetersPerSecond.of(getBackLeftModule().getState().velocity));
              },
              this));

  /** Builds a swerve chassis. */
  public SwerveChassis() {
    super();
  }

  /** Disables the active speeds helper. */
  public void disableSpeedHelper() {
    speedsHelper = Optional.empty();
  }

  /**
   * Enables a speeds helper, which rewrites the requested speeds every loop.
   *
   * @param speedsHelper the helper to enable
   */
  public void enableSpeedHelper(SpeedsHelper speedsHelper) {
    speedsHelper.initialize();
    this.speedsHelper = Optional.of(speedsHelper);
  }

  @Override
  public ChassisVelocities getCurrentSpeeds() {
    return currentSpeeds;
  }

  /**
   * Returns the robot accelerations.
   *
   * @return the current accelerations
   */
  public ChassisAccels getCurrentAccels() {
    return currentAccels;
  }

  /**
   * Returns what the skid detector last saw.
   *
   * @return the latest skid result
   */
  public SkidDetector.Result getSkidResult() {
    return skidResult;
  }

  /**
   * Returns how fast the robot is turning, for the skid detector.
   *
   * <p>Defaults to the kinematics answer, which is honest but circular: it is derived from the same
   * four modules the detector is trying to catch lying. Override it with the gyro's angular
   * velocity, the one measurement a sliding wheel cannot corrupt, and the detector gets sharper.
   *
   * @return the angular velocity, in radians per second
   */
  protected double getAngularVelocityRadiansPerSecond() {
    return currentSpeeds.omega;
  }

  /**
   * Returns the gravity-compensated forward (+X) linear acceleration in the robot frame for {@link
   * SlipAwarePoseEstimator}, in meters per second squared.
   *
   * <p>Returns {@link Double#NaN} by default, which causes the estimator to degrade gracefully to
   * wheel/gyro odometry without slip detection and emit a one-time warning. Override with {@link
   * OverPigeon#getLinearAccelerationXMetersPerSecondSquared()}:
   *
   * <pre>{@code
   * @Override
   * protected double getMeasuredAccelerationXMetersPerSecondSquared() {
   *   return pigeon.getLinearAccelerationXMetersPerSecondSquared();
   * }
   * }</pre>
   *
   * @return forward linear acceleration in {@code m/s^2}, or {@link Double#NaN} when unavailable
   */
  protected double getMeasuredAccelerationXMetersPerSecondSquared() {
    return Double.NaN;
  }

  /**
   * Returns the gravity-compensated leftward (+Y) linear acceleration in the robot frame for {@link
   * SlipAwarePoseEstimator}, in meters per second squared.
   *
   * <p>Returns {@link Double#NaN} by default. Override alongside {@link
   * #getMeasuredAccelerationXMetersPerSecondSquared()} using {@link
   * OverPigeon#getLinearAccelerationYMetersPerSecondSquared()}.
   *
   * @return leftward linear acceleration in {@code m/s^2}, or {@link Double#NaN} when unavailable
   */
  protected double getMeasuredAccelerationYMetersPerSecondSquared() {
    return Double.NaN;
  }

  /**
   * Returns how hard the robot is being accelerated in the floor plane, for the collision detector.
   *
   * <p>Derived automatically from {@link #getMeasuredAccelerationXMetersPerSecondSquared()} and
   * {@link #getMeasuredAccelerationYMetersPerSecondSquared()} when overridden; otherwise zero,
   * leaving collision detection switched off unless overridden directly.
   *
   * @return the acceleration magnitude, in g
   */
  protected double getMeasuredAccelerationGs() {
    double ax = getMeasuredAccelerationXMetersPerSecondSquared();
    double ay = getMeasuredAccelerationYMetersPerSecondSquared();
    if (Double.isFinite(ax) && Double.isFinite(ay)) {
      return Math.hypot(ax, ay) / OverPigeon.kStandardGravityMetersPerSecondSquared;
    }
    return 0.0;
  }

  /**
   * Returns whether the robot has been hit recently.
   *
   * @return whether the collision flag is raised
   */
  public boolean isColliding() {
    return collisionDetector.isColliding(Timer.getMonotonicTimestamp());
  }

  @Override
  public Pose2d getEstimatedPose() {
    return latestPose;
  }

  @Override
  public void resetOdometry(Pose2d initPose) {
    odometry.resetPosition(getRotation2d(), modulesPositions, initPose);
    // Refresh the cache getEstimatedPose() serves. Without this the estimator knows the new pose
    // but every reader keeps seeing the old one until the next periodic(), and CommandScheduler
    // runs subsystem periodics BEFORE it initializes commands. A path follower is handed
    // resetPose, which lands here, as its reset consumer and getEstimatedPose as its pose
    // supplier, so a reset-then-follow scheduled from a trigger would start the path from the
    // pre-reset pose.
    latestPose = odometry.getEstimatedPosition();
  }

  /**
   * Samples the pose estimator at a past timestamp.
   *
   * @param timestampSeconds the FPGA timestamp to sample at
   * @return the estimated pose at that time, empty if it is outside the estimator's buffer
   */
  public Optional<Pose2d> getEstimatedPoseAt(double timestampSeconds) {
    return odometry.sampleAt(timestampSeconds);
  }

  /**
   * Feeds a structured AprilTag vision measurement into {@link SlipAwarePoseEstimator}, if vision
   * measurements are currently being accepted.
   *
   * @param measurement the vision measurement to fuse
   * @return {@code true} if the measurement was accepted and fused; {@code false} if ignored or
   *     rejected by gating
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
   * Returns the learned robot-frame mounting offset for {@code cameraId}, or {@link
   * SlipAwarePoseEstimator.CameraOffset#ZERO} if unavailable.
   *
   * @param cameraId camera index
   * @return learned camera mounting offset
   */
  public SlipAwarePoseEstimator.CameraOffset getLearnedCameraOffset(int cameraId) {
    return odometry == null
        ? SlipAwarePoseEstimator.CameraOffset.ZERO
        : odometry.getLearnedCameraOffset(cameraId);
  }

  /**
   * Sets whether vision measurements are fused into the estimator.
   *
   * @param acceptingVisionMeasurements whether to accept vision measurements
   */
  public void setAcceptingVisionMeasurements(boolean acceptingVisionMeasurements) {
    this.acceptingVisionMeasurements = acceptingVisionMeasurements;
  }

  /** Sets the odometry heading to zero, keeping the translation. */
  public void resetHeading() {
    resetHeading(0);
  }

  /**
   * Sets the odometry heading, keeping the translation.
   *
   * @param angleDegrees the desired heading, in degrees
   */
  public void resetHeading(double angleDegrees) {
    Pose2d actualOdometry = getEstimatedPose();
    Pose2d newOdometry =
        new Pose2d(
            actualOdometry.getX(), actualOdometry.getY(), Rotation2d.fromDegrees(angleDegrees));
    resetOdometry(newOdometry);
  }

  public Command resetHeadingCommand() {
    double headingDegrees = UtilityFunctions.isRedAlliance() ? 180.0 : 0.0;
    return Commands.runOnce(() -> this.resetHeading(headingDegrees));
  }

  /**
   * Points the wheels into an X so the robot resists being pushed.
   *
   * @param enabled whether X mode is engaged
   */
  public void setXMode(boolean enabled) {
    if (enabled == xModeEnabled) {
      return;
    }
    xModeEnabled = enabled;

    // Braked through the drive requests rather than the neutral mode config. Writing the config
    // blocked the loop on four motor acknowledgements every time X mode toggled.
    getFrontLeftModule().setDriveBrakeOverride(enabled);
    getFrontRightModule().setDriveBrakeOverride(enabled);
    getBackLeftModule().setDriveBrakeOverride(enabled);
    getBackRightModule().setDriveBrakeOverride(enabled);
  }

  @Override
  public void setTargetSpeeds(ChassisVelocities speeds) {
    // Copied rather than aliased. A caller usually owns one ChassisVelocities it
    // refills every loop,
    // and periodic() hands a speeds helper something it may rewrite in place.
    desiredSpeeds = new ChassisVelocities(speeds.vx, speeds.vy, speeds.omega);
  }

  /**
   * Returns how long it has been since the last periodic call, for discretizing the speeds.
   *
   * <p>Measured rather than taken from {@link RobotConstants#kLoopTime}, because that constant only
   * describes reality if robot code drives the CommandScheduler at exactly that rate. A robot that
   * leaves the scheduler on the default TimedRobot period gets half the compensation it needs, and
   * nothing says so.
   *
   * @return the elapsed time, in seconds
   */
  private double getPeriodicPeriod() {
    double now = Timer.getMonotonicTimestamp();
    double period = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;

    // First call, and the gap either side of a SysId routine, land outside anything
    // plausible. Fall
    // back to the configured period instead of discretizing by zero, which is a
    // silent no-op.
    return period > 0.0 && period < 0.5 ? period : RobotConstants.kLoopTime;
  }

  private void setModuleStates(SwerveModuleVelocity[] desiredStates) {
    getFrontLeftModule().setState(desiredStates[0]);
    getFrontRightModule().setState(desiredStates[1]);
    getBackLeftModule().setState(desiredStates[2]);
    getBackRightModule().setState(desiredStates[3]);
  }

  /**
   * Returns the SysId quasistatic command.
   *
   * @param direction the direction to characterize in
   * @return the command
   */
  public Command sysIdQuadstatic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(() -> {
              characterizing = true;
              sysIdVoltage(0);
            }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.quasistatic(direction))
        .finallyDo(() -> characterizing = false);
  }

  /**
   * Returns the SysId dynamic command.
   *
   * @param direction the direction to characterize in
   * @return the command
   */
  public Command sysIdDinamic(SysIdRoutine.Direction direction) {
    return Commands.sequence(
            Commands.runOnce(() -> {
              characterizing = true;
              sysIdVoltage(0);
            }),
            Commands.waitSeconds(0.5),
            sysIdRoutine.dynamic(direction))
        .finallyDo(() -> characterizing = false);
  }

  /**
   * Applies a raw voltage to every drive motor, used by SysId.
   *
   * @param voltage the voltage to apply
   */
  public void sysIdVoltage(double voltage) {
    getFrontLeftModule().setVoltageDrive(voltage);
    getFrontRightModule().setVoltageDrive(voltage);
    getBackRightModule().setVoltageDrive(voltage);
    getBackLeftModule().setVoltageDrive(voltage);
  }

  private void updateOdometry(double periodSeconds) {
    double now = Timer.getMonotonicTimestamp();
    double imuAx = getMeasuredAccelerationXMetersPerSecondSquared();
    double imuAy = getMeasuredAccelerationYMetersPerSecondSquared();
    if ((!Double.isFinite(imuAx) || !Double.isFinite(imuAy)) && !warnedMissingImuAcceleration) {
      warnedMissingImuAcceleration = true;
      DriverStationErrors.reportWarning(
          "SwerveChassis: getMeasuredAccelerationX/YMetersPerSecondSquared() not overridden; "
              + "SlipAwarePoseEstimator is running without IMU slip detection.",
          false);
    }

    double accelGs =
        (Double.isFinite(imuAx) && Double.isFinite(imuAy))
            ? Math.hypot(imuAx, imuAy) / OverPigeon.kStandardGravityMetersPerSecondSquared
            : getMeasuredAccelerationGs();
    collisionDetector.update(accelGs, now);

    odometry.updateWithTime(now, getRotation2d(), modulesPositions, imuAx, imuAy);
    latestPose = odometry.getEstimatedPosition();
    currentSpeeds = getKinematics().toChassisVelocities(modulesStates);

    // Differentiated over the period actually measured. The two argument
    // constructor assumes 20 ms,
    // so on a robot scheduling its loop faster every reported acceleration came out
    // scaled by the
    // ratio -- half, at a 10 ms loop -- and TargetingWhileMoving under-corrected by
    // the same
    // factor.
    currentAccels = new ChassisAccels(currentSpeeds, lastSpeeds, periodSeconds);

    // Measured only, for now: nothing downstream acts on it. Watch
    // /Swerve/Chassis/SkidRatio on a
    // real log first, because the threshold that separates a slipping wheel from a
    // carpet seam is
    // a property of your carpet and your wheels, not something to guess in a
    // library.
    skidResult =
        skidDetector.detect(
            modulesStates, getKinematics().getModules(), getAngularVelocityRadiansPerSecond());

    Logging.logDouble(
        "/Swerve/Chassis/SkidRatio", skidResult.ratio, "", Logging.Destination.LOG_ONLY);
    Logging.logBoolean(
        "/Swerve/Chassis/Skidding", skidResult.skidding, Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/Chassis/PoseEstimator/SlipMagnitude",
        odometry.getSlipMagnitudeMetersPerSecondSquared(),
        "m/s^2",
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
    lastSpeeds = currentSpeeds;
  }

  /**
   * Publishes chassis telemetry, recorded and live.
   *
   * <p>Three separate sets of signals used to carry the same numbers: LinearX/Y/Angular,
   * SpeedX/Y/Omega and the DesiredSpeeds array were all the requested speeds, spelled three ways.
   * They are one ChassisVelocities struct now, and the measured speeds are published beside them,
   * which is what you actually want when the robot is not going where it was asked to.
   */
  public void shuffleboardPeriodic() {
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/DesiredSpeeds", desiredSpeeds, Logging.Destination.BOTH);
    Logging.logChassisSpeeds(
        "/Swerve/Chassis/CurrentSpeeds", currentSpeeds, Logging.Destination.BOTH);

    Logging.logDouble(
        "/Swerve/Chassis/Accel/X",
        currentAccels.axMetersPerSecondSquared,
        "m/s^2",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Accel/Y",
        currentAccels.ayMetersPerSecondSquared,
        "m/s^2",
        Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/Accel/Omega",
        currentAccels.omegaRadiansPerSecondSquared,
        "rad/s^2",
        Logging.Destination.BOTH);

    Logging.logBoolean(
        "/Swerve/Chassis/AcceptingVision", acceptingVisionMeasurements, Logging.Destination.BOTH);
    if (odometry != null) {
      Logging.logBoolean(
          "/Swerve/Chassis/PoseEstimator/Slipping",
          odometry.isSlipping(),
          Logging.Destination.BOTH);
      Logging.logDouble(
          "/Swerve/Chassis/PoseEstimator/PositionStdDev",
          odometry.getPositionStdDevMeters(),
          "m",
          Logging.Destination.BOTH);
      Logging.logDouble(
          "/Swerve/Chassis/PoseEstimator/HeadingStdDev",
          odometry.getHeadingStdDevRadians(),
          "rad",
          Logging.Destination.BOTH);
    }

    // The arrays of measured and target states are what AdvantageScope's swerve view consumes.
    Logging.logModuleStates("/Swerve/Modules/States", modulesStates, Logging.Destination.BOTH);
    targetStates[0] = getFrontLeftModule().getTargetState();
    targetStates[1] = getFrontRightModule().getTargetState();
    targetStates[2] = getBackLeftModule().getTargetState();
    targetStates[3] = getBackRightModule().getTargetState();
    Logging.logModuleStates("/Swerve/Modules/TargetStates", targetStates, Logging.Destination.BOTH);
    Logging.logModulePositions(
        "/Swerve/Modules/Positions", modulesPositions, Logging.Destination.LOG_ONLY);

    getFrontLeftModule().shuffleboardPeriodic();
    getFrontRightModule().shuffleboardPeriodic();
    getBackRightModule().shuffleboardPeriodic();
    getBackLeftModule().shuffleboardPeriodic();
  }

  @Override
  public void periodic() {
    if (!configuredChassis) {
      throw new IllegalStateException("Have not called SwerveBase.configureSwerveBase!!!");
    }

    updateModuleInputs();

    if (characterizing) {
      return;
    }

    double periodSeconds = getPeriodicPeriod();

    ChassisVelocities targetSpeeds =
        new ChassisVelocities(desiredSpeeds.vx, desiredSpeeds.vy, desiredSpeeds.omega);
    speedsHelper.ifPresent(helper -> helper.alterSpeed(targetSpeeds));

    modulesPositions[0] = getFrontLeftModule().getPosition();
    modulesPositions[1] = getFrontRightModule().getPosition();
    modulesPositions[2] = getBackLeftModule().getPosition();
    modulesPositions[3] = getBackRightModule().getPosition();

    modulesStates[0] = getFrontLeftModule().getState();
    modulesStates[1] = getFrontRightModule().getState();
    modulesStates[2] = getBackLeftModule().getState();
    modulesStates[3] = getBackRightModule().getState();

    SwerveModuleVelocity[] desiredStates =
        getKinematics().toSwerveModuleVelocities(targetSpeeds.discretize(periodSeconds));
    SwerveDriveKinematics.desaturateWheelVelocities(desiredStates, getMaxModuleSpeed());

    if (xModeEnabled) {
      desiredStates[0] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45));
      desiredStates[1] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45));
      desiredStates[2] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45));
      desiredStates[3] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45));
    }

    updateOdometry(periodSeconds);

    Logging.logPose("/Swerve/Chassis/Pose", latestPose, Logging.Destination.BOTH);

    setModuleStates(desiredStates);
  }
}
