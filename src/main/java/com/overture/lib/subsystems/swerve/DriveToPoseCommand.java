// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Profiled holonomic point-to-point pose controller command inspired by 6328's {@code DriveToPose},
 * 254's {@code AutoAlignToPoseCommand}, and 2910's {@code DRIVE_TO_POINT}.
 *
 * <p>Drives translation along the line of sight with a zero-overshoot C1-continuous PTOS braking
 * curve derived from {@link ChassisProfile}, delegates heading to the chassis's physics-derived
 * {@link HeadingController}, supports optional moving-target velocity feedforward, and exposes
 * {@link #atGoal()} and {@link #withinTolerance(double, Rotation2d)} for superstructure triggers
 * and smooth auto-align handoffs.
 *
 * <p>Runs continuously until cancelled (or ended via {@link #untilAtGoal()}) so holding a driver
 * button maintains lock on the goal pose even if nudged by a defender.
 */
public final class DriveToPoseCommand extends Command {
  private static final double kDefaultLinearKp = 4.0;
  private static final double kDefaultPosToleranceMeters = 0.02;
  private static final double kDefaultHeadingToleranceRad = Units.degreesToRadians(1.0);
  private static final double kDefaultFfMinRadiusMeters = 0.10;
  private static final double kDefaultFfMaxRadiusMeters = 0.80;
  private static final double kVelocityDeadbandMeters = 0.005;

  /**
   * Motion limits, gains, tolerances, and feedforward blending radii for {@link
   * DriveToPoseCommand}.
   *
   * @param maxVelocityMps maximum linear translation speed, in m/s
   * @param maxAccelMps2 maximum linear acceleration and braking deceleration, in m/s^2
   * @param linearKp small-error proportional gain in {@code (m/s)/m}
   * @param positionToleranceMeters Euclidean position tolerance for {@link #atGoal()}, in meters
   * @param headingToleranceRadians wrapped heading tolerance for {@link #atGoal()}, in radians
   * @param ffMinRadiusMeters inner radius where velocity feedforward drops to zero, in meters
   * @param ffMaxRadiusMeters outer radius where velocity feedforward reaches full strength, in
   *     meters
   */
  public record Constraints(
      double maxVelocityMps,
      double maxAccelMps2,
      double linearKp,
      double positionToleranceMeters,
      double headingToleranceRadians,
      double ffMinRadiusMeters,
      double ffMaxRadiusMeters) {

    /**
     * Validates that all numeric constraint fields are finite and non-negative with positive speed
     * and acceleration caps.
     *
     * @param maxVelocityMps max linear speed in m/s
     * @param maxAccelMps2 max linear accel/decel in m/s^2
     * @param linearKp small-error proportional gain in (m/s)/m
     * @param positionToleranceMeters goal position tolerance in meters
     * @param headingToleranceRadians goal heading tolerance in radians
     * @param ffMinRadiusMeters inner feedforward taper radius in meters
     * @param ffMaxRadiusMeters outer feedforward taper radius in meters
     */
    public Constraints {
      if (!Double.isFinite(maxVelocityMps) || maxVelocityMps <= 0.0) {
        throw new IllegalArgumentException("maxVelocityMps must be finite and > 0");
      }
      if (!Double.isFinite(maxAccelMps2) || maxAccelMps2 <= 0.0) {
        throw new IllegalArgumentException("maxAccelMps2 must be finite and > 0");
      }
      if (!Double.isFinite(linearKp) || linearKp <= 0.0) {
        throw new IllegalArgumentException("linearKp must be finite and > 0");
      }
      if (!Double.isFinite(positionToleranceMeters) || positionToleranceMeters < 0.0) {
        throw new IllegalArgumentException("positionToleranceMeters must be finite and >= 0");
      }
      if (!Double.isFinite(headingToleranceRadians) || headingToleranceRadians < 0.0) {
        throw new IllegalArgumentException("headingToleranceRadians must be finite and >= 0");
      }
      if (!Double.isFinite(ffMinRadiusMeters)
          || !Double.isFinite(ffMaxRadiusMeters)
          || ffMinRadiusMeters < 0.0
          || ffMaxRadiusMeters < ffMinRadiusMeters) {
        throw new IllegalArgumentException("ffMin/ffMax radii must satisfy 0 <= min <= max");
      }
    }

    /**
     * Derives zero-tuning motion constraints directly from a robot's {@link ChassisProfile}. Use
     * this as the starting point for any auto-align or scoring pose command.
     *
     * @param profile physical drivetrain specification
     * @return profile-derived point-to-point motion constraints
     */
    public static Constraints fromProfile(ChassisProfile profile) {
      Objects.requireNonNull(profile, "profile");
      double maxVel = Math.max(0.5, 0.90 * profile.maxModuleSpeedMetersPerSec());
      Translation3d com = profile.currentCenterOfMass();
      double maxAcc =
          PoseProfileMath.defaultMaxAccelMps2(
              profile.defaultCoF(),
              ChassisProfile.kGravityMps2,
              com.getZ(),
              profile.minSupportMarginMeters(com));
      return new Constraints(
          maxVel,
          maxAcc,
          kDefaultLinearKp,
          kDefaultPosToleranceMeters,
          kDefaultHeadingToleranceRad,
          kDefaultFfMinRadiusMeters,
          kDefaultFfMaxRadiusMeters);
    }

    /**
     * Creates constraints with custom speed and acceleration caps while keeping default gains and
     * tolerances. Use this for gentler approach speeds (such as climbing or delicate scoring).
     *
     * @param maxVelocityMps maximum linear speed, in m/s
     * @param maxAccelMps2 maximum linear acceleration/deceleration, in m/s^2
     * @return custom-capped point-to-point motion constraints
     */
    public static Constraints of(double maxVelocityMps, double maxAccelMps2) {
      return new Constraints(
          maxVelocityMps,
          maxAccelMps2,
          kDefaultLinearKp,
          kDefaultPosToleranceMeters,
          kDefaultHeadingToleranceRad,
          kDefaultFfMinRadiusMeters,
          kDefaultFfMaxRadiusMeters);
    }

    /**
     * Returns a copy of these constraints with updated goal tolerances. Use this when an action
     * needs looser or tighter {@link #atGoal()} thresholds.
     *
     * @param positionToleranceMeters Euclidean translation tolerance, in meters
     * @param headingTolerance wrapped heading tolerance
     * @return updated constraints copy
     */
    public Constraints withTolerances(double positionToleranceMeters, Rotation2d headingTolerance) {
      Objects.requireNonNull(headingTolerance, "headingTolerance");
      return new Constraints(
          maxVelocityMps,
          maxAccelMps2,
          linearKp,
          positionToleranceMeters,
          Math.abs(headingTolerance.getRadians()),
          ffMinRadiusMeters,
          ffMaxRadiusMeters);
    }
  }

  private final SwerveChassis chassis;
  private final Supplier<Pose2d> targetPoseSupplier;
  private final Supplier<ChassisSpeeds> targetVelocityFfSupplier;
  private final Constraints constraints;
  private final DoubleSupplier clockSeconds;

  private volatile Pose2d lastTargetPose = new Pose2d();
  private double profileSpeedMps = 0.0;
  private double lastTargetApproachSpeed = 0.0;
  private double lastTimestampSec = Double.NaN;
  private volatile double lastDistanceMeters = Double.POSITIVE_INFINITY;
  private volatile double lastHeadingErrorRad = Double.POSITIVE_INFINITY;
  private volatile boolean atGoal = false;

  /**
   * Creates a point-to-point drive command using {@link Constraints#fromProfile(ChassisProfile)}
   * and zero velocity feedforward. Prefer {@link SwerveChassis#driveToPose(Supplier)} in robot
   * code.
   *
   * @param chassis target swerve chassis
   * @param targetPoseSupplier supplier returning the desired field-relative goal pose
   */
  public DriveToPoseCommand(SwerveChassis chassis, Supplier<Pose2d> targetPoseSupplier) {
    this(
        chassis,
        targetPoseSupplier,
        ChassisSpeeds::new,
        Constraints.fromProfile(Objects.requireNonNull(chassis, "chassis").getProfile()),
        Timer::getFPGATimestamp);
  }

  /**
   * Creates a point-to-point drive command with custom {@link Constraints} and optional
   * field-relative target velocity feedforward. Prefer {@link SwerveChassis#driveToPose} in robot
   * code.
   *
   * @param chassis target swerve chassis
   * @param targetPoseSupplier supplier returning the desired field-relative goal pose
   * @param targetVelocityFfSupplier supplier returning field-relative target velocity feedforward
   *     (m/s, rad/s)
   * @param constraints motion limits and tolerances
   */
  public DriveToPoseCommand(
      SwerveChassis chassis,
      Supplier<Pose2d> targetPoseSupplier,
      Supplier<ChassisSpeeds> targetVelocityFfSupplier,
      Constraints constraints) {
    this(
        chassis,
        targetPoseSupplier,
        targetVelocityFfSupplier,
        constraints,
        Timer::getFPGATimestamp);
  }

  /** Package-private constructor injecting a deterministic clock for unit tests. */
  DriveToPoseCommand(
      SwerveChassis chassis,
      Supplier<Pose2d> targetPoseSupplier,
      Supplier<ChassisSpeeds> targetVelocityFfSupplier,
      Constraints constraints,
      DoubleSupplier clockSeconds) {
    this.chassis = Objects.requireNonNull(chassis, "chassis");
    this.targetPoseSupplier = Objects.requireNonNull(targetPoseSupplier, "targetPoseSupplier");
    this.targetVelocityFfSupplier =
        Objects.requireNonNull(targetVelocityFfSupplier, "targetVelocityFfSupplier");
    this.constraints = Objects.requireNonNull(constraints, "constraints");
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    addRequirements(chassis);
  }

  @Override
  public void initialize() {
    Pose2d currentPose = chassis.getEstimatedPose();
    lastTargetPose = Objects.requireNonNullElse(targetPoseSupplier.get(), currentPose);
    PoseProfileMath.PoseError error = PoseProfileMath.computeError(currentPose, lastTargetPose);
    ChassisSpeeds robotSpeeds = chassis.getCurrentSpeeds();
    PoseProfileMath.FieldVelocity fieldVel =
        PoseProfileMath.robotToFieldVelocity(
            robotSpeeds.vxMetersPerSecond,
            robotSpeeds.vyMetersPerSecond,
            currentPose.getRotation());
    profileSpeedMps =
        Math.min(
            constraints.maxVelocityMps(),
            PoseProfileMath.closingSpeedMps(error, fieldVel.vxMps(), fieldVel.vyMps()));
    lastTimestampSec = clockSeconds.getAsDouble();
    updateErrorFields(error);
    chassis.setHighRateController(this::calculateHighRateOutput);
  }

  @Override
  public void execute() {
    logTelemetry();
  }

  @Override
  public void end(boolean interrupted) {
    chassis.setHighRateController(null);
    chassis.setTargetSpeeds(new ChassisSpeeds());
  }

  /** Evaluates the PTOS profile, heading controller, and force FF at the inner control rate. */
  private HighRateChassisController.ControlOutput calculateHighRateOutput(ChassisState state) {
    double dt = measureDt(state.timestampSeconds());
    Pose2d currentPose = state.pose();
    lastTargetPose = Objects.requireNonNullElse(targetPoseSupplier.get(), currentPose);
    ChassisSpeeds ff =
        Objects.requireNonNullElseGet(targetVelocityFfSupplier.get(), ChassisSpeeds::new);
    PoseProfileMath.PoseError error = PoseProfileMath.computeError(currentPose, lastTargetPose);
    updateErrorFields(error);
    double prevProfileSpeed = profileSpeedMps;
    ChassisSpeeds fieldCmd = computeFieldCommand(state, error, ff, dt);
    ChassisForces forces =
        computeProfileForces(currentPose, error, prevProfileSpeed, lastTargetApproachSpeed, dt);
    return HighRateChassisController.ControlOutput.of(
        chassis.fieldToRobotRelative(fieldCmd), forces);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * Returns a wrapped command that ends automatically as soon as {@link #atGoal()} becomes {@code
   * true}. Use this in autonomous sequences where the next step should start immediately upon
   * reaching the target pose.
   *
   * @return self-terminating pose-alignment command
   */
  public Command untilAtGoal() {
    return until(this::atGoal);
  }

  /**
   * Returns whether the robot is currently within this command's configured position and heading
   * tolerances of the target pose. Use this to trigger scoring mechanisms or exit autonomous steps.
   *
   * @return {@code true} when position and heading errors are both within configured tolerances
   */
  public boolean atGoal() {
    return atGoal;
  }

  /**
   * Evaluates whether the robot is currently within custom translation and heading tolerances of
   * the latest target pose. Use this for staged triggers (for example, pre-raising an elevator
   * within 0.40 m before final scoring tolerance is reached).
   *
   * @param positionToleranceMeters Euclidean distance tolerance, in meters
   * @param headingTolerance absolute wrapped heading tolerance
   * @return {@code true} when current pose is within both custom tolerances
   */
  public boolean withinTolerance(double positionToleranceMeters, Rotation2d headingTolerance) {
    Objects.requireNonNull(headingTolerance, "headingTolerance");
    Pose2d target = Objects.requireNonNullElse(targetPoseSupplier.get(), lastTargetPose);
    return PoseProfileMath.withinTolerance(
        chassis.getEstimatedPose(),
        target,
        positionToleranceMeters,
        Math.abs(headingTolerance.getRadians()));
  }

  /**
   * Returns the most recently evaluated Euclidean distance to the target pose, in meters. Use this
   * for telemetry or custom scoring-readiness logic.
   *
   * @return distance to target pose, in meters
   */
  public double getDistanceToTargetMeters() {
    return lastDistanceMeters;
  }

  /**
   * Returns the most recently evaluated wrapped heading error to the target pose, in radians. Use
   * this for telemetry or custom alignment checks.
   *
   * @return signed heading error in {@code [-pi, pi]} radians
   */
  public double getHeadingErrorRadians() {
    return lastHeadingErrorRad;
  }

  /** Computes the field-relative velocity command for the current inner control tick. */
  private ChassisSpeeds computeFieldCommand(
      ChassisState state, PoseProfileMath.PoseError error, ChassisSpeeds ff, double dt) {
    Pose2d currentPose = state.pose();
    ChassisSpeeds robotSpeeds = state.measuredSpeeds();
    PoseProfileMath.FieldVelocity measuredField =
        PoseProfileMath.robotToFieldVelocity(
            robotSpeeds.vxMetersPerSecond,
            robotSpeeds.vyMetersPerSecond,
            currentPose.getRotation());
    double measuredClosing =
        PoseProfileMath.closingSpeedMps(error, measuredField.vxMps(), measuredField.vyMps());
    double targetApproachSpeed =
        PoseProfileMath.ptosApproachSpeedMps(
            error.distanceMeters(),
            constraints.maxVelocityMps(),
            constraints.maxAccelMps2(),
            constraints.linearKp(),
            kVelocityDeadbandMeters);
    lastTargetApproachSpeed = targetApproachSpeed;
    profileSpeedMps =
        PoseProfileMath.stepApproachSpeed(
            profileSpeedMps, measuredClosing, targetApproachSpeed, constraints.maxAccelMps2(), dt);
    double ffScale =
        PoseProfileMath.ffScale(
            error.distanceMeters(),
            constraints.ffMinRadiusMeters(),
            constraints.ffMaxRadiusMeters());
    PoseProfileMath.FieldVelocity fieldVel =
        PoseProfileMath.resolveFieldVelocity(
            error,
            profileSpeedMps,
            ff.vxMetersPerSecond,
            ff.vyMetersPerSecond,
            ffScale,
            constraints.maxVelocityMps());
    double omega =
        chassis.calculateHeadingOmega(
            state, lastTargetPose.getRotation(), ff.omegaRadiansPerSecond);
    return new ChassisSpeeds(fieldVel.vxMps(), fieldVel.vyMps(), omega);
  }

  /** Computes analytical line-of-sight acceleration force feedforward for the current tick. */
  private ChassisForces computeProfileForces(
      Pose2d currentPose,
      PoseProfileMath.PoseError error,
      double prevProfileSpeed,
      double targetApproachSpeed,
      double dt) {
    if (error.distanceMeters() <= kVelocityDeadbandMeters || dt <= 1e-4) {
      return ChassisForces.ZERO;
    }
    double rawAccel = (profileSpeedMps - prevProfileSpeed) / dt;
    // Never inject braking force while the PTOS curve still wants higher speed.
    if (targetApproachSpeed > prevProfileSpeed && rawAccel < 0.0) {
      rawAccel = 0.0;
    }
    double accelAlong =
        MathUtil.clamp(rawAccel, -constraints.maxAccelMps2(), constraints.maxAccelMps2());
    double forceMagN = chassis.getProfile().massKg() * accelAlong;
    double scale = forceMagN / error.distanceMeters();
    return ChassisForces.fromFieldRelative(
        error.dxMeters() * scale, error.dyMeters() * scale, 0.0, currentPose.getRotation());
  }

  /** Measures elapsed loop time since the previous execution, falling back to nominal 20 ms. */
  private double measureDt(double now) {
    double dt = now - lastTimestampSec;
    lastTimestampSec = now;
    return (Double.isFinite(dt) && dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  /** Updates cached distance, heading error, and {@code atGoal} flags from {@code error}. */
  private void updateErrorFields(PoseProfileMath.PoseError error) {
    lastDistanceMeters = error.distanceMeters();
    lastHeadingErrorRad = error.headingErrorRadians();
    atGoal =
        lastDistanceMeters <= constraints.positionToleranceMeters()
            && Math.abs(lastHeadingErrorRad) <= constraints.headingToleranceRadians();
  }

  /** Logs target pose, tracking error, and goal status through {@link Logging}. */
  private void logTelemetry() {
    Logging.logStruct(
        "/Swerve/DriveToPose/TargetPose",
        Pose2d.struct,
        lastTargetPose,
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Swerve/DriveToPose/DistanceMeters", lastDistanceMeters, "m", Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/DriveToPose/HeadingErrorDeg",
        Units.radiansToDegrees(lastHeadingErrorRad),
        "deg",
        Logging.Destination.LOG_ONLY);
    Logging.logBoolean("/Swerve/DriveToPose/AtGoal", atGoal, Logging.Destination.BOTH);
  }
}
