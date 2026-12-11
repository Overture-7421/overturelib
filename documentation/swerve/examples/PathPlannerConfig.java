// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import com.overture.lib.subsystems.swerve.ChassisForces;
import com.overture.lib.subsystems.swerve.HighRateChassisController;
import com.overture.lib.utils.UtilityFunctions;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Hands the chassis to PathPlanner for both {@link AutoBuilder} autos and true 100 Hz trajectory
 * tracking via {@link com.overture.lib.subsystems.swerve.SwerveChassis#followHighRate}.
 *
 * <p>This is robot code. OvertureLib does not know PathPlanner exists, so this class is the only
 * place the two meet, and a robot that follows its paths some other way never installs it.
 */
public final class PathPlannerConfig {
  /** Gains correcting position error along a path. */
  private static final PIDConstants kTranslationPID = new PIDConstants(6.0, 0.0, 0.0);

  /** Gains correcting heading error along a path. */
  private static final PIDConstants kRotationPID = new PIDConstants(6.0, 0.0, 0.0);

  private static RobotConfig cachedRobotConfig;

  private PathPlannerConfig() {}

  /** Loads and caches {@link RobotConfig} from {@code deploy/pathplanner/settings.json}. */
  private static RobotConfig robotConfig() {
    if (cachedRobotConfig == null) {
      try {
        cachedRobotConfig = RobotConfig.fromGUISettings();
      } catch (Exception e) {
        throw new RuntimeException(
            "Failed to load the PathPlanner RobotConfig from GUI settings", e);
      }
    }
    return cachedRobotConfig;
  }

  /**
   * Configures PathPlanner's {@link AutoBuilder} (with per-wheel {@link ChassisForces}
   * feedforward). Call once after the chassis is built and before creating any auto chooser.
   *
   * @param chassis the drivetrain PathPlanner will drive
   */
  public static void configure(Chassis chassis) {
    AutoBuilder.configure(
        chassis::getEstimatedPose,
        chassis::resetPose,
        chassis::getCurrentSpeeds,
        (speeds, feedforwards) ->
            chassis.setTargetSpeeds(
                speeds,
                ChassisForces.fromPerWheelRobotRelative(
                    feedforwards.robotRelativeForcesXNewtons(),
                    feedforwards.robotRelativeForcesYNewtons())),
        new PPHolonomicDriveController(kTranslationPID, kRotationPID),
        robotConfig(),
        UtilityFunctions::isRedAlliance,
        chassis);
  }

  /**
   * Follows a {@link PathPlannerPath} inside {@link Chassis#followHighRate} so trajectory sampling,
   * holonomic PID, and per-wheel {@link ChassisForces} feedforward all evaluate at 100 Hz against
   * fresh 250 Hz odometry.
   *
   * @param chassis the drivetrain to drive
   * @param bluePath path authored on the Blue alliance side (flipped automatically on Red)
   * @param resetPose {@code true} on the first path of an auto to seed pose at the start
   * @return 100 Hz trajectory-following command requiring {@code chassis}
   */
  public static Command followPathHighRate(
      Chassis chassis, PathPlannerPath bluePath, boolean resetPose) {
    return Commands.defer(
        () -> {
          PathPlannerPath activePath =
              UtilityFunctions.isRedAlliance() ? bluePath.flipPath() : bluePath;
          PathPlannerTrajectory trajectory =
              activePath.generateTrajectory(
                  chassis.getCurrentSpeeds(),
                  chassis.getEstimatedPose().getRotation(),
                  robotConfig());
          PPHolonomicDriveController controller =
              new PPHolonomicDriveController(kTranslationPID, kRotationPID);
          AtomicReference<Double> startTimestamp = new AtomicReference<>(Double.NaN);
          AtomicBoolean finished = new AtomicBoolean(false);

          Command reset =
              resetPose
                  ? Commands.runOnce(() -> chassis.resetPose(trajectory.getInitialPose()))
                  : Commands.none();

          Command follow =
              chassis
                  .followHighRate(
                      state -> {
                        double t0 = startTimestamp.get();
                        if (Double.isNaN(t0)) {
                          t0 = state.timestampSeconds();
                          startTimestamp.set(t0);
                          controller.reset(state.pose(), state.measuredSpeeds());
                        }
                        double elapsed = state.timestampSeconds() - t0;
                        if (elapsed >= trajectory.getTotalTimeSeconds()) {
                          finished.set(true);
                          return HighRateChassisController.ControlOutput.of(new ChassisSpeeds());
                        }
                        PathPlannerTrajectoryState goal = trajectory.sample(elapsed);
                        ChassisSpeeds speeds =
                            controller.calculateRobotRelativeSpeeds(state.pose(), goal);
                        ChassisForces forces =
                            ChassisForces.fromPerWheelRobotRelative(
                                goal.feedforwards.robotRelativeForcesXNewtons(),
                                goal.feedforwards.robotRelativeForcesYNewtons());
                        return HighRateChassisController.ControlOutput.of(speeds, forces);
                      })
                  .until(finished::get);

          return Commands.sequence(reset, follow);
        },
        Set.of(chassis));
  }
}
