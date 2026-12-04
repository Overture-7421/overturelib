package com.overture.lib.subsystems.swerve;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.math.VisionMeasurement;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.sensors.OverPigeon;
import com.overture.lib.subsystems.swerve.dynamics.BatteryBudget;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import com.overture.lib.subsystems.swerve.dynamics.GripEstimator;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpoint;
import com.overture.lib.subsystems.swerve.dynamics.SwerveSetpointGenerator;
import com.overture.lib.subsystems.swerve.dynamics.WeightTransferModel;
import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableRegistry;
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.MathUtil;
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.stream.Stream;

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
  private final SwerveModuleState[] moduleStates = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };
  private final SwerveModuleState[] targetStates = new SwerveModuleState[4];
  private final double[] driveStatorCurrents = new double[4];

  private Pose2d latestPose = new Pose2d();
  private ChassisSpeeds currentSpeeds = new ChassisSpeeds();
  private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
  private ChassisAccels currentAccels = new ChassisAccels();
  private SwerveSetpoint currentSetpoint;

  private static final Translation2d kOrigin = new Translation2d();

  // Per-loop intents: automatically cleared at the end of every periodic() so interrupted commands
  // can never leave stuck velocities, X-mode, heading locks, or off-center pivots behind.
  private ChassisSpeeds pendingSpeeds = new ChassisSpeeds();
  private boolean pendingXMode = false;
  private Translation2d pendingCenterOfRotation = kOrigin;
  private Translation2d activeCenterOfRotation = kOrigin;
  private final List<SpeedModifier> pendingModifiers = new ArrayList<>(4);

  private boolean acceptingVisionMeasurements = true;
  private boolean characterizing = false;
  private ChassisState latestChassisState = null;
  private boolean outputsFlushed = true;
  private double lastPeriodicTimestamp = Timer.getFPGATimestamp();
  private double lastAlertTimestamp = 0.0;
  private double lastTunableTimestamp = 0.0;
  private double stallDurationSeconds = 0.0;
  private double filteredAccelX = 0.0;
  private double filteredAccelY = 0.0;

  private static final double kFieldSkewLeadSeconds = 0.015;
  private static final String kPersistedGripKey = "OvertureLib/Swerve/EstimatedMu";
  private boolean wasEnabled = false;

  private final SysIdRoutine sysIdRoutine;

  public SwerveChassis(SwerveChassisConfig config) {
    Objects.requireNonNull(config, "config");
    this.profile = config.profile;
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
                        .linearPosition(Meters.of(this.modules[i].getPosition().distanceMeters))
                        .linearVelocity(
                            MetersPerSecond.of(this.modules[i].getState().speedMetersPerSecond));
                  }
                },
                this));
    this.signalGroups = buildSignalGroups(this.modules, this.pigeon);

    this.kinematics = new SwerveDriveKinematics(profile.moduleLocations());
    this.setpointGenerator = new SwerveSetpointGenerator(profile, kinematics);
    this.gripEstimator = new GripEstimator(profile);
    this.batteryBudget =
        new BatteryBudget(
            config.batteryVoltageFloorV,
            config.minDrivetrainBudgetAmps,
            config.maxDrivetrainBudgetAmps);

    readSensors();
    Rotation2d initialGyro = Objects.requireNonNullElse(getRotation2d(), Rotation2d.kZero);
    this.odometry =
        new SlipAwarePoseEstimator(
            kinematics, initialGyro, modulePositions, new Pose2d(), config.estimatorConfig);
    Tunables.publish("/Swerve/Chassis/PoseEstimator", odometry);

    if (Preferences.containsKey(kPersistedGripKey)) {
      gripEstimator.setEstimatedMu(Preferences.getDouble(kPersistedGripKey, profile.defaultCoF()));
    }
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

    Rotation2d[] initAngles = {
      moduleStates[0].angle, moduleStates[1].angle, moduleStates[2].angle, moduleStates[3].angle
    };
    this.currentSetpoint = SwerveSetpoint.stationary(initAngles, profile.massKg());
  }

  private static BaseStatusSignal[][] buildSignalGroups(SwerveModule[] mods, OverPigeon pigeon) {
    boolean oneBus = true;
    for (int i = 1; i < mods.length; i++) {
      oneBus &= mods[i].getCanBus().equals(mods[0].getCanBus());
    }
    if (oneBus && pigeon.getCanBus().equals(mods[0].getCanBus())) {
      BaseStatusSignal[] all =
          Stream.concat(
                  Arrays.stream(mods).flatMap(m -> Arrays.stream(m.getInputSignals())),
                  Arrays.stream(pigeon.getOdometrySignals()))
              .toArray(BaseStatusSignal[]::new);
      return new BaseStatusSignal[][] {all};
    }
    BaseStatusSignal[][] groups = new BaseStatusSignal[mods.length + 1][];
    for (int i = 0; i < mods.length; i++) {
      groups[i] = mods[i].getInputSignals();
    }
    groups[mods.length] = pigeon.getOdometrySignals();
    return groups;
  }

  /* ============================= Public State & Geometry API ============================= */

  public Pose2d getEstimatedPose() {
    return latestPose;
  }

  /**
   * Returns the field-frame pose of an arbitrary robot-frame point (e.g. an arm end-effector,
   * corner turret, or swerve module), sharing the robot's heading.
   *
   * <p>Pass {@code () -> chassis.getPoseOf(armTip)} and {@code () -> chassis.getSpeedsOf(armTip)}
   * to a path follower or alignment controller while running {@link #pivotAround(Translation2d)} to
   * drive that point along paths as if it were the robot center.
   */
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

  /**
   * Returns the measured robot-relative velocities of an arbitrary robot-frame point (e.g. an arm
   * tip or off-center turret), accounting for {@code omega x r}.
   */
  public ChassisSpeeds getSpeedsOf(Translation2d pointInRobotMeters) {
    Objects.requireNonNull(pointInRobotMeters, "pointInRobotMeters");
    return toPointSpeeds(currentSpeeds, pointInRobotMeters);
  }

  /** Returns the active center of rotation in robot coordinates (meters) from the latest loop. */
  public Translation2d getCenterOfRotation() {
    return activeCenterOfRotation;
  }

  /**
   * Transforms robot-relative velocities expressed at {@code centerOfRotationMeters} into exact
   * chassis-center velocities ({@code v_0 = v_p - omega x p}).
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
   * Transforms robot-relative chassis-center velocities into the velocity of {@code
   * pointInRobotMeters} ({@code v_p = v_0 + omega x p}).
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

  public ChassisAccels getCurrentAccels() {
    return currentAccels;
  }

  private double getGyroOmegaRadiansPerSecond() {
    return pigeon.getCachedAngularVelocityZRadiansPerSecond();
  }

  public Rotation2d getRotation2d() {
    return pigeon.getLatencyCompensatedRotation2d();
  }

  /**
   * Converts field-relative chassis velocities into robot-relative velocities with angular-rate
   * phase-lead compensation so simultaneous translation and fast rotation track straight in field
   * space without sideways skew.
   */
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
    return collisionDetector.isColliding(Timer.getFPGATimestamp());
  }

  public double getEstimatedGripMu() {
    return gripEstimator.getEstimatedMu();
  }

  /**
   * Resets the online carpet grip estimate to the chassis profile default and clears any persisted
   * {@code Preferences} entry (use when swapping to fresh tread or changing fields).
   */
  public void resetEstimatedGrip() {
    gripEstimator.resetEstimatedMu();
    Preferences.remove(kPersistedGripKey);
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
  public void setTargetSpeeds(ChassisSpeeds speeds) {
    pendingSpeeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
  }

  /** Requests X-mode braking for this loop only (auto-clears after periodic). */
  public void requestXMode() {
    pendingXMode = true;
  }

  /** Adds a self-expiring speed modifier for this loop only. */
  public void addSpeedModifier(SpeedModifier modifier) {
    pendingModifiers.add(Objects.requireNonNull(modifier, "modifier"));
  }

  /**
   * Sets the robot-frame center of rotation (in meters) for this loop only (auto-resets to chassis
   * center after periodic).
   */
  public void setCenterOfRotation(Translation2d centerOfRotationMeters) {
    pendingCenterOfRotation =
        Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
  }

  /**
   * Shifts the center of rotation to a fixed robot-frame point (e.g. a corner turret or swerve
   * module) for as long as the command runs; does not require the chassis and auto-resets on end.
   */
  public Command pivotAround(Translation2d centerOfRotationMeters) {
    Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationMeters));
  }

  /**
   * Shifts the center of rotation dynamically (e.g. a moving arm end-effector) for as long as the
   * command runs; does not require the chassis and auto-resets on end.
   */
  public Command pivotAround(Supplier<Translation2d> centerOfRotationSupplier) {
    Objects.requireNonNull(centerOfRotationSupplier, "centerOfRotationSupplier");
    return Commands.run(() -> setCenterOfRotation(centerOfRotationSupplier.get()));
  }

  /**
   * Field-oriented 2D dodge arc: hold {@code holdButton} while keeping Left-Stick driving
   * uninterrupted, and flick {@code fieldFlickSupplier} in any field direction to dodge toward that
   * side of the current travel line. Flick strength scales lateral dodge distance; releasing {@code
   * holdButton} mid-arc stops immediately for a lane change, while keeping it held returns the
   * robot to its original travel line rotated {@code 180 deg}. Subsequent flicks while {@code
   * holdButton} remains held chain or cancel into a new dodge immediately. Bind with {@code
   * button.onTrue(...)}.
   *
   * @param holdButton supplier returning true while the dodge button remains held
   * @param fieldFlickSupplier alliance-aware 2D field-oriented right-stick vector in {@code [-1,
   *     1]^2} ({@code +X} = blue-to-red upfield, {@code +Y} = blue-left)
   * @param rumbleOutput optional controller rumble consumer in {@code [0, 1]} (nullable)
   * @param config dodge tuning parameters
   * @return dodge command active for the duration of {@code holdButton}
   */
  public Command dodge(
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput,
      SwerveDodge.Config config) {
    return SwerveDodge.createCommand(this, holdButton, fieldFlickSupplier, rumbleOutput, config);
  }

  /**
   * Alliance-aware 2D field-oriented dodge bound to {@code driver}'s right stick and rumble. Bind
   * with {@code driver.rightBumper().onTrue(chassis.dodge(driver.rightBumper(), driver, config))}.
   */
  public Command dodge(
      BooleanSupplier holdButton, OverXboxController driver, SwerveDodge.Config config) {
    Objects.requireNonNull(driver, "driver");
    return dodge(holdButton, driver::getFieldOrientedRightStick, driver::setRumble, config);
  }

  /**
   * Alliance-aware 2D field-oriented dodge with default tuning bound to {@code driver}'s right
   * stick and rumble. Bind with {@code
   * driver.rightBumper().onTrue(chassis.dodge(driver.rightBumper(), driver))}.
   */
  public Command dodge(BooleanSupplier holdButton, OverXboxController driver) {
    return dodge(holdButton, driver, new SwerveDodge.Config());
  }

  /** Drives field-relative from velocity suppliers (m/s, m/s, rad/s). */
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
   * Layers zero-tuning 2nd-order field-point aiming onto whatever is driving the chassis, pointing
   * the robot's front ({@code +X}) at {@code fieldTargetMeters} with automatic angular-velocity and
   * angular-acceleration feedforward while moving.
   */
  public Command aimAtPoint(Supplier<Translation2d> fieldTargetMeters) {
    return aimAtPoint(fieldTargetMeters, Rotation2d.kZero);
  }

  /**
   * Layers zero-tuning 2nd-order field-point aiming onto whatever is driving the chassis, pointing
   * {@code robotFaceOffset} (e.g. {@code 180 deg} for a rear shooter) at {@code fieldTargetMeters}
   * with automatic angular-velocity and angular-acceleration feedforward while moving.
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

  /** Layers a translation speed multiplier (e.g. slow mode); auto-expires on release. */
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
   * Computes physics-derived PTOS heading omega using the 200 Hz gyro yaw rate, live carpet grip,
   * and optional 1st-order target angular-rate feedforward.
   */
  public double calculateHeadingOmega(
      ChassisState state, Rotation2d targetHeading, double targetOmegaFeedforwardRadPerSec) {
    return calculateHeadingOmega(state, targetHeading, targetOmegaFeedforwardRadPerSec, 0.0);
  }

  /**
   * Computes physics-derived PTOS heading omega using the 200 Hz gyro yaw rate, live carpet grip,
   * and both 1st-order ({@code omega_ff}) and 2nd-order ({@code alpha_ff}) target feedforwards.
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
        gripEstimator.getEstimatedMu());
  }

  /**
   * Computes physics-derived PTOS heading omega to keep {@code robotFaceOffset} (e.g. {@code 0 deg}
   * front or {@code 180 deg} rear shooter) aimed at {@code fieldTargetMeters}, automatically
   * supplying exact 1st- and 2nd-order moving-target feedforwards from {@code state}.
   */
  public double calculateAimPointOmega(
      ChassisState state, Translation2d fieldTargetMeters, Rotation2d robotFaceOffset) {
    Rotation2d heading = state.pose().getRotation();
    Translation2d pos = state.pose().getTranslation();
    Translation2d delta = fieldTargetMeters.minus(pos);
    double r2 = delta.getX() * delta.getX() + delta.getY() * delta.getY();
    if (r2 < 1e-6) {
      return 0.0;
    }
    Rotation2d targetHeading = delta.getAngle().plus(robotFaceOffset);

    // Clamp effective range floor (~0.50 m) for derivative feedforwards so close-range passes
    // never amplify velocity or vision jitter into spin spikes.
    double effR2 = Math.max(0.25, r2);
    ChassisSpeeds fieldVel = ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
    double vx = fieldVel.vxMetersPerSecond;
    double vy = fieldVel.vyMetersPerSecond;
    if (Math.hypot(vx, vy) < 0.12) {
      return calculateHeadingOmega(state, targetHeading, 0.0, 0.0);
    }
    double dx = delta.getX();
    double dy = delta.getY();
    double omegaFf = (dy * vx - dx * vy) / effR2;
    // Exact geometric bearing acceleration 2 * omega_ff * (d . v) / r^2 (uses clean velocity only,
    // avoiding 50x finite-difference wheel acceleration noise).
    double alphaFf = 2.0 * omegaFf * (dx * vx + dy * vy) / effR2;
    return calculateHeadingOmega(state, targetHeading, omegaFf, alphaFf);
  }

  /* =============================== SysId Characterization =============================== */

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
    for (SwerveModule m : modules) {
      m.setVoltageDriveStraight(volts);
    }
  }

  /* =============================== Control Loop (Intent) =============================== */

  @Override
  public void periodic() {
    boolean enabled = DriverStation.isEnabled();
    if (wasEnabled && !enabled) {
      double prev =
          Preferences.containsKey(kPersistedGripKey)
              ? Preferences.getDouble(kPersistedGripKey, Double.NaN)
              : Double.NaN;
      double next = gripEstimator.finishSessionAndComputePersistedMu(prev);
      if (Double.isFinite(next)) {
        Preferences.setDouble(kPersistedGripKey, next);
      }
    }
    wasEnabled = enabled;

    // Fallback for callers that do not invoke flushOutputs() after CommandScheduler.run().
    if (!outputsFlushed && latestChassisState != null) {
      flushOutputs();
    }
    readSensors();
    double dt = measurePeriod();
    latestChassisState = updateOdometry(dt);
    outputsFlushed = false;
  }

  /**
   * Resolves all commands and speed modifiers scheduled during {@code CommandScheduler.run()},
   * advances {@link SwerveSetpointGenerator}, and commands all four modules on the SAME robot tick
   * (eliminating the 20 ms scheduler pipeline lag).
   *
   * <p>Call once per robot loop immediately after {@code CommandScheduler.getInstance().run()}. If
   * omitted, {@link #periodic()} flushes automatically on the following tick.
   */
  public void flushOutputs() {
    if (outputsFlushed || latestChassisState == null) {
      return;
    }
    // Incorporate any vision pose corrections fused after periodic() during this scheduler tick.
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
      SwerveSetpoint setpoint = constrainDynamics(desired, state);
      applySetpoint(setpoint);
    }

    publishTelemetryAndAlerts(state.timestampSeconds());
    clearLoopIntents();
    outputsFlushed = true;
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
    double now = Timer.getFPGATimestamp();
    double dt = now - lastPeriodicTimestamp;
    lastPeriodicTimestamp = now;
    return (dt > 0.0 && dt < 0.5) ? dt : RobotConstants.kLoopTime;
  }

  private ChassisState updateOdometry(double dt) {
    double now = Timer.getFPGATimestamp();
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
    currentSpeeds = kinematics.toChassisSpeeds(moduleStates);
    currentAccels = new ChassisAccels(currentSpeeds, lastSpeeds, dt);
    lastSpeeds = currentSpeeds;

    // Track filtered actual horizontal acceleration (IMU when available, else wheel-derived
    // including the centripetal omega x v term so off-center pivoting models real load transfer).
    double rawAx =
        Double.isFinite(ax)
            ? ax
            : currentAccels.axMetersPerSecondSquared
                - currentSpeeds.omegaRadiansPerSecond * currentSpeeds.vyMetersPerSecond;
    double rawAy =
        Double.isFinite(ay)
            ? ay
            : currentAccels.ayMetersPerSecondSquared
                + currentSpeeds.omegaRadiansPerSecond * currentSpeeds.vxMetersPerSecond;
    double accelAlpha = MathUtil.clamp(dt / (0.02 + dt), 0.25, 0.75);
    filteredAccelX += accelAlpha * (rawAx - filteredAccelX);
    filteredAccelY += accelAlpha * (rawAy - filteredAccelY);
    double effectiveAccelMag =
        Double.isFinite(accelMag) ? accelMag : Math.hypot(filteredAccelX, filteredAccelY);

    if (!Double.isFinite(accelMag)) {
      collisionDetector.update(
          effectiveAccelMag / OverPigeon.kStandardGravityMetersPerSecondSquared, now);
    }

    if (!collisionDetector.isColliding(now)) {
      double gyroOmega = getGyroOmegaRadiansPerSecond();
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

  private SwerveSetpoint constrainDynamics(ChassisSpeeds desired, ChassisState state) {
    if (pendingXMode) {
      SwerveModuleState[] xStates = new SwerveModuleState[4];
      for (int i = 0; i < 4; i++) {
        xStates[i] = new SwerveModuleState(0.0, kXModeAngles[i]);
      }
      currentSetpoint =
          new SwerveSetpoint(
              new ChassisSpeeds(),
              xStates,
              new double[4],
              new double[4],
              currentSetpoint.wheelNormalLoadsN,
              0.0);
      return currentSetpoint;
    }

    double battV = RobotController.getBatteryVoltage();
    double mu = gripEstimator.getEstimatedMu();
    double budgetA = batteryBudget.getCurrentBudgetA();
    // Sustained wall/defense stall protection: if the robot is pinned (< 0.25 m/s) for > 0.25 s
    // while commanding > 1.0 m/s, trim supply budget so motors don't waste battery spinning in
    // place.
    double measSpeed = Math.hypot(currentSpeeds.vxMetersPerSecond, currentSpeeds.vyMetersPerSecond);
    double desSpeed = Math.hypot(desired.vxMetersPerSecond, desired.vyMetersPerSecond);
    if (desSpeed > 1.0 && measSpeed < 0.25) {
      stallDurationSeconds += state.dtSeconds();
    } else {
      stallDurationSeconds = 0.0;
    }
    if (stallDurationSeconds >= 0.25) {
      budgetA = Math.min(budgetA, 55.0);
    }
    double[] gripScale = gripEstimator.getWheelGripScale();

    // Directional closed-loop anti-windup: prevent the internal setpoint from winding up ahead of
    // measured chassis velocity during steer transit, slip, or current limits, and snap phantom
    // lead to zero immediately when braking or reversing so the robot never coasts past stick
    // release.
    SwerveSetpoint seedSetpoint = reanchorSetpoint(desired, state);

    currentSetpoint =
        setpointGenerator.generate(
            seedSetpoint,
            desired,
            state.dtSeconds(),
            battV,
            mu,
            budgetA,
            gripScale,
            activeCenterOfRotation);
    return currentSetpoint;
  }

  private SwerveSetpoint reanchorSetpoint(ChassisSpeeds desired, ChassisState state) {
    ChassisSpeeds sp = currentSetpoint.chassisSpeeds;
    boolean colliding = collisionDetector.isColliding(state.timestampSeconds());
    boolean lockPivot = activeCenterOfRotation.getNorm() > 1e-4;

    if (lockPivot) {
      double vErr =
          Math.hypot(
              sp.vxMetersPerSecond - currentSpeeds.vxMetersPerSecond,
              sp.vyMetersPerSecond - currentSpeeds.vyMetersPerSecond);
      if (!colliding && vErr <= 1.2) {
        return currentSetpoint;
      }
      ChassisSpeeds spPivot = toPointSpeeds(sp, activeCenterOfRotation);
      ChassisSpeeds measPivot = toPointSpeeds(currentSpeeds, activeCenterOfRotation);
      double blend = colliding ? 0.65 : Math.min(0.4, (vErr - 1.2) * 0.35);
      ChassisSpeeds anchoredPivot =
          new ChassisSpeeds(
              spPivot.vxMetersPerSecond
                  + blend * (measPivot.vxMetersPerSecond - spPivot.vxMetersPerSecond),
              spPivot.vyMetersPerSecond
                  + blend * (measPivot.vyMetersPerSecond - spPivot.vyMetersPerSecond),
              spPivot.omegaRadiansPerSecond
                  + blend * (measPivot.omegaRadiansPerSecond - spPivot.omegaRadiansPerSecond));
      return rebuildAnchoredSetpoint(toChassisCenterSpeeds(anchoredPivot, activeCenterOfRotation));
    }

    if (colliding) {
      return rebuildAnchoredSetpoint(
          new ChassisSpeeds(
              sp.vxMetersPerSecond
                  + 0.65 * (currentSpeeds.vxMetersPerSecond - sp.vxMetersPerSecond),
              sp.vyMetersPerSecond
                  + 0.65 * (currentSpeeds.vyMetersPerSecond - sp.vyMetersPerSecond),
              sp.omegaRadiansPerSecond
                  + 0.65 * (currentSpeeds.omegaRadiansPerSecond - sp.omegaRadiansPerSecond)));
    }

    double errX = sp.vxMetersPerSecond - currentSpeeds.vxMetersPerSecond;
    double errY = sp.vyMetersPerSecond - currentSpeeds.vyMetersPerSecond;
    double goalX = desired.vxMetersPerSecond - currentSpeeds.vxMetersPerSecond;
    double goalY = desired.vyMetersPerSecond - currentSpeeds.vyMetersPerSecond;
    double goalMag = Math.hypot(goalX, goalY);

    double newErrX;
    double newErrY;
    if (goalMag < 0.06) {
      double errMag = Math.hypot(errX, errY);
      double cap = 0.14;
      double s = errMag > cap ? cap / errMag : 1.0;
      newErrX = errX * s;
      newErrY = errY * s;
    } else {
      double gx = goalX / goalMag;
      double gy = goalY / goalMag;
      double px = -gy;
      double py = gx;
      double along = errX * gx + errY * gy;
      double perp = errX * px + errY * py;
      // Zero reverse windup immediately; cap forward lead to ~0.55 m/s so wheel slip / current
      // saturation cannot wind up the setpoint while preserving full acceleration headroom.
      double clampedAlong = MathUtil.clamp(along, 0.0, Math.min(goalMag, 0.55));
      // Rapidly bleed off stale cross-track setpoint velocity during slaloms/circles.
      double clampedPerp = MathUtil.clamp(perp * 0.55, -0.25, 0.25);
      newErrX = clampedAlong * gx + clampedPerp * px;
      newErrY = clampedAlong * gy + clampedPerp * py;
    }

    double errOm = sp.omegaRadiansPerSecond - currentSpeeds.omegaRadiansPerSecond;
    double goalOm = desired.omegaRadiansPerSecond - currentSpeeds.omegaRadiansPerSecond;
    double newErrOm;
    if (Math.abs(goalOm) < 0.08) {
      newErrOm = MathUtil.clamp(errOm, -0.22, 0.22);
    } else if (errOm * goalOm < 0.0) {
      newErrOm = 0.0;
    } else {
      double maxOmLead = Math.min(Math.abs(goalOm), 0.90);
      newErrOm = MathUtil.clamp(errOm, -maxOmLead, maxOmLead);
    }

    double anchoredVx = currentSpeeds.vxMetersPerSecond + newErrX;
    double anchoredVy = currentSpeeds.vyMetersPerSecond + newErrY;
    double anchoredOm = currentSpeeds.omegaRadiansPerSecond + newErrOm;
    if (Math.hypot(anchoredVx - sp.vxMetersPerSecond, anchoredVy - sp.vyMetersPerSecond) < 1e-3
        && Math.abs(anchoredOm - sp.omegaRadiansPerSecond) < 1e-3) {
      return currentSetpoint;
    }
    return rebuildAnchoredSetpoint(new ChassisSpeeds(anchoredVx, anchoredVy, anchoredOm));
  }

  private SwerveSetpoint rebuildAnchoredSetpoint(ChassisSpeeds anchored) {
    SwerveModuleState[] anchoredMods = kinematics.toSwerveModuleStates(anchored);
    for (int i = 0; i < 4; i++) {
      if (Math.abs(anchoredMods[i].speedMetersPerSecond) < 1e-3) {
        anchoredMods[i] = new SwerveModuleState(0.0, currentSetpoint.moduleStates[i].angle);
      } else {
        anchoredMods[i].optimize(currentSetpoint.moduleStates[i].angle);
      }
    }
    return new SwerveSetpoint(
        anchored,
        anchoredMods,
        currentSetpoint.wheelFeedforwardNewtons,
        currentSetpoint.wheelFeedforwardAccelMps2,
        currentSetpoint.wheelNormalLoadsN,
        currentSetpoint.estimatedDrivetrainSupplyCurrentA,
        currentSetpoint.azimuthVelocitiesRadPerSec);
  }

  private void applySetpoint(SwerveSetpoint setpoint) {
    double ampsPerNewton = profile.statorAmpsPerNewton();
    double newtonsPerAmp = profile.newtonsPerStatorAmp();
    double motorROhms =
        Math.max(
            0.01,
            profile.driveMotor().nominalVoltageVolts
                / Math.max(1.0, profile.driveMotor().stallCurrentAmps));
    double wheelCirc = Math.PI * 2.0 * profile.wheelRadiusMeters();
    double battV = MathUtil.clamp(RobotController.getBatteryVoltage(), 6.0, 14.0);

    // Direct grip- and battery-clamped TorqueCurrentFOC path when FOC is active: lets heavy wheels
    // use their full transferred normal load (> 80 A) while strictly capping light wheels at
    // mu * N_i and guaranteeing total accelerating supply stays within budget.
    if (modules[0].isUsingTorqueCurrentControl()) {
      double mu = gripEstimator.getEstimatedMu();
      double[] gripTrim = gripEstimator.getWheelGripScale();
      double budgetA = batteryBudget.getCurrentBudgetA();
      if (stallDurationSeconds >= 0.25) {
        budgetA = Math.min(budgetA, 55.0);
      }

      double derivedKV = profile.derivedKVVoltsPerWheelRps();
      double kpAccelAmpsPerRps = MathUtil.clamp(0.85 * derivedKV / motorROhms, 22.0, 32.0);
      double kpBrakeAmpsPerRps = MathUtil.clamp(1.45 * derivedKV / motorROhms, 38.0, 52.0);
      double statorCeilingA = profile.statorCurrentLimitAmps();
      // Compute real-time normal loads from actual measured acceleration (weight transfer follows
      // true acceleration, not commanded acceleration -- so if one axle saturates, the other axle
      // automatically knows its real remaining normal load and picks up the slack).
      double[] liveLoadsN =
          WeightTransferModel.computeNormalLoads(
              profile, profile.currentCenterOfMass(), filteredAccelX, filteredAccelY);

      SwerveModuleState[] conditioned = new SwerveModuleState[4];
      double[] cmdAmps = new double[4];
      double[] wheelVels = new double[4];
      double totalPosSupplyA = 0.0;

      for (int i = 0; i < 4; i++) {
        SwerveModuleState raw = setpoint.moduleStates[i];
        SwerveModuleState cond = modules[i].conditionTargetState(raw);
        conditioned[i] = cond;
        boolean flipped = SwerveModule.wasAngleFlipped(raw.angle, cond.angle);
        double sign = flipped ? -1.0 : 1.0;

        double measVel = modules[i].getState().speedMetersPerSecond;
        wheelVels[i] = measVel;
        double vErrRps = (cond.speedMetersPerSecond - measVel) / wheelCirc;
        double targetRps = cond.speedMetersPerSecond / wheelCirc;

        double ffAmps = sign * setpoint.wheelFeedforwardNewtons[i] * ampsPerNewton;
        boolean braking = (vErrRps * measVel) < -0.05 || (ffAmps * measVel) < -5.0;
        double dragAmps =
            (!braking && Math.abs(cond.speedMetersPerSecond) > 0.05)
                ? Math.copySign(2.0, cond.speedMetersPerSecond) + 0.45 * targetRps
                : 0.0;
        double kpUse = braking ? kpBrakeAmpsPerRps : kpAccelAmpsPerRps;
        double rawAmps = ffAmps + kpUse * vErrRps + dragAmps;

        // Per-wheel tire grip limit from live measured weight transfer: mu * N_i_live * gripTrim.
        double trim = gripTrim != null ? gripTrim[i] : 1.0;
        double gripLimitN = 0.96 * mu * liveLoadsN[i] * trim;
        double gripLimitA = MathUtil.clamp(gripLimitN * ampsPerNewton, 12.0, statorCeilingA);
        cmdAmps[i] = MathUtil.clamp(rawAmps, -gripLimitA, gripLimitA);

        if (cmdAmps[i] * measVel > 0.0) {
          totalPosSupplyA +=
              profile.estimateSupplyCurrentAmps(cmdAmps[i] * newtonsPerAmp, measVel, battV);
        }
      }

      // Enforce live battery supply budget strictly on positive accelerating power draw
      // (braking draws no battery supply power and keeps 100% full grip force).
      double supplyScale =
          (Double.isFinite(budgetA) && totalPosSupplyA > budgetA + 1e-3)
              ? MathUtil.clamp(budgetA / totalPosSupplyA, 0.15, 1.0)
              : 1.0;

      for (int i = 0; i < 4; i++) {
        double amps = cmdAmps[i];
        if (supplyScale < 1.0 && amps * wheelVels[i] > 0.0) {
          amps *= supplyScale;
        }
        // Anti-overspeed duty cap: when accelerating, cap duty cycle just above target wheel
        // back-EMF + IR drop + tire slip margin so an unloaded wheel cannot spin up wildly while
        // grounded tires retain full longitudinal slip authority for peak traction.
        double maxDuty = 1.0;
        if (amps * wheelVels[i] >= 0.0 && Math.abs(conditioned[i].speedMetersPerSecond) > 0.05) {
          double targetRotorOmega =
              (Math.abs(conditioned[i].speedMetersPerSecond) / profile.wheelRadiusMeters())
                  * profile.driveGearRatio();
          double targetBackEmf = targetRotorOmega / profile.driveMotor().KvRadPerSecPerVolt;
          double neededV = targetBackEmf + Math.abs(amps) * motorROhms + 2.0;
          maxDuty = MathUtil.clamp(neededV / battV, 0.35, 1.0);
        }
        modules[i].setDirectTorqueCurrentState(
            conditioned[i], setpoint.azimuthVelocitiesRadPerSec[i], amps, maxDuty, pendingXMode);
      }
      return;
    }

    for (int i = 0; i < 4; i++) {
      double ffAmps = setpoint.wheelFeedforwardNewtons[i] * ampsPerNewton;
      double ffVolts = MathUtil.clamp(ffAmps * motorROhms, -4.0, 4.0);
      // When actively braking (feedforward opposes wheel motion), cancel forward kS/kV drag terms
      // which Phoenix applies in the direction of velocity and would otherwise oppose deceleration.
      double wheelVel = setpoint.moduleStates[i].speedMetersPerSecond;
      if (ffAmps * wheelVel < -5.0) {
        ffVolts -= Math.copySign(0.25, wheelVel);
        double wheelRpsAbs = Math.abs(wheelVel) / wheelCirc;
        ffAmps -= Math.copySign(2.0 + 0.5 * wheelRpsAbs, wheelVel);
      }
      modules[i].setState(
          setpoint.moduleStates[i],
          setpoint.azimuthVelocitiesRadPerSec[i],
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

    if (now - lastTunableTimestamp >= 0.1) {
      lastTunableTimestamp = now;
      TunableRegistry.update();
    }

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
    pendingSpeeds = new ChassisSpeeds();
    pendingXMode = false;
    pendingCenterOfRotation = kOrigin;
    pendingModifiers.clear();
  }
}
