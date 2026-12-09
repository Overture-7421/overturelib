// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.SlipAwarePoseEstimator;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig.ResolvedModuleConfig;
import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics;
import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Package-private telemetry publisher, connection-alert scheduler, and dashboard tunable binder for
 * {@link SwerveChassis}.
 */
final class ChassisTelemetry {
  private static final double kAlertPeriodSeconds = 0.25;

  private final String[] moduleFeedForwardPaths = new String[4];
  private final String[] moduleAppliedVoltagePaths = new String[4];
  private double lastAlertTimestamp = 0.0;

  /**
   * Precomputes per-module telemetry paths from resolved module names.
   *
   * @param resolvedMods four resolved module configurations (FL, FR, BL, BR)
   */
  ChassisTelemetry(ResolvedModuleConfig[] resolvedMods) {
    for (int i = 0; i < 4; i++) {
      String name = resolvedMods[i].moduleName();
      moduleFeedForwardPaths[i] = "/Swerve/Modules/" + name + "/FeedForward";
      moduleAppliedVoltagePaths[i] = "/Swerve/Modules/" + name + "/AppliedVoltage";
    }
  }

  /**
   * Publishes pose estimator, dodge, and dynamics dashboard tunables for {@code chassis}.
   *
   * @param chassis owning chassis for reset callbacks
   * @param odometry pose estimator tunable
   * @param dodgeConfig dodge configuration tunable
   */
  static void publishTunables(
      SwerveChassis chassis, SlipAwarePoseEstimator odometry, SwerveDodge.Config dodgeConfig) {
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
                    chassis.resetEstimatedGrip();
                  }
                },
                TunableConfig.of(TunableOption.GET_ON_CHANGE));
          }
        });
  }

  /**
   * Publishes chassis pose, speeds, dynamics estimators, pose-estimator diagnostics, module states,
   * and periodic device connection alerts.
   *
   * @param now current monotonic timestamp, in seconds
   * @param latestPose latest estimated field pose
   * @param currentSpeeds latest measured robot-relative chassis velocities
   * @param activeCor active robot-frame center of rotation, in meters
   * @param dynamics vehicle physics pipeline
   * @param odometry slip-aware pose estimator
   * @param ioInputs latest refreshed sensor snapshot
   * @param lastCommandedStates latest commanded module states
   * @param io hardware seam for periodic disconnection alert updates
   */
  void publishAll(
      double now,
      Pose2d latestPose,
      ChassisSpeeds currentSpeeds,
      Translation2d activeCor,
      DrivetrainDynamics dynamics,
      SlipAwarePoseEstimator odometry,
      DrivetrainIO.Inputs ioInputs,
      SwerveModuleState[] lastCommandedStates,
      DrivetrainIO io) {
    publishChassisAndDynamics(latestPose, currentSpeeds, activeCor, dynamics);
    publishPoseEstimator(odometry);
    publishModules(ioInputs, lastCommandedStates);
    updateAlertsIfDue(now, io);
  }

  /** Logs robot pose, desired/measured speeds, active pivot, and online dynamics estimates. */
  private void publishChassisAndDynamics(
      Pose2d latestPose,
      ChassisSpeeds currentSpeeds,
      Translation2d activeCor,
      DrivetrainDynamics dynamics) {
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
        "/Swerve/Chassis/CenterOfRotation/X", activeCor.getX(), "m", Logging.Destination.BOTH);
    Logging.logDouble(
        "/Swerve/Chassis/CenterOfRotation/Y", activeCor.getY(), "m", Logging.Destination.BOTH);
  }

  /** Logs slip flags, covariance std-devs, and vision acceptance counts. */
  private void publishPoseEstimator(SlipAwarePoseEstimator odometry) {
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
  }

  /** Logs measured/target module states, positions, feedforward commands, and drive voltages. */
  private void publishModules(
      DrivetrainIO.Inputs ioInputs, SwerveModuleState[] lastCommandedStates) {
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
  }

  /** Refreshes CAN disconnection alerts at 4 Hz to avoid per-tick overhead. */
  private void updateAlertsIfDue(double now, DrivetrainIO io) {
    if (now - lastAlertTimestamp >= kAlertPeriodSeconds) {
      lastAlertTimestamp = now;
      io.updateConnectionAlerts();
    }
  }
}
