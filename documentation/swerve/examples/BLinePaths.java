// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.Path;
import com.overture.lib.subsystems.swerve.ChassisState;
import com.overture.lib.subsystems.swerve.HighRateChassisController;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Hands the chassis to BLine and runs {@link FollowPathV2} at 100 Hz inside {@link
 * com.overture.lib.subsystems.swerve.SwerveChassis#followHighRate}.
 *
 * <p>This is robot code. OvertureLib does not know BLine exists, so this class is the only place
 * the two meet. Build one of these in {@code RobotContainer} and ask it for every path command.
 *
 * <p>Note: paths with BLine event triggers that schedule WPILib commands must run on the main 50 Hz
 * {@code CommandScheduler} thread instead of inside {@code followHighRate} (use {@link
 * #followWithEvents(String)} for those).
 */
public final class BLinePaths {
  private static final double kHighRatePeriodSec = 0.01;

  private final Chassis chassis;

  /**
   * Wires BLine to the chassis.
   *
   * @param chassis the drivetrain BLine will drive
   */
  public BLinePaths(Chassis chassis) {
    this.chassis = chassis;
  }

  /**
   * Follows a path at 100 Hz via {@link Chassis#followHighRate} from wherever the robot currently
   * is. Use for every path after the first path of an auto.
   *
   * @param pathName the path file in {@code deploy/autos/paths}, without {@code .json}
   * @return 100 Hz path-following command requiring {@code chassis}
   */
  public Command follow(String pathName) {
    return buildHighRate(new Path(pathName), false);
  }

  /**
   * Resets pose to the start of a path, then follows it at 100 Hz via {@link
   * Chassis#followHighRate}. Use for the first path of an auto only.
   *
   * @param pathName the path file in {@code deploy/autos/paths}, without {@code .json}
   * @return 100 Hz path-following command with initial pose reset
   */
  public Command resetAndFollow(String pathName) {
    return buildHighRate(new Path(pathName), true);
  }

  /**
   * Follows a path containing BLine event triggers on the main 50 Hz {@code CommandScheduler}
   * thread (so event triggers can safely schedule WPILib commands while inner drivetrain dynamics
   * still run at 100 Hz).
   *
   * @param pathName the path file in {@code deploy/autos/paths}, without {@code .json}
   * @return standard scheduler-driven BLine command requiring {@code chassis}
   */
  public Command followWithEvents(String pathName) {
    Path path = new Path(pathName);
    FollowPathV2.Builder builder =
        new FollowPathV2.Builder(
                DriveType.SWERVE,
                chassis,
                chassis::getEstimatedPose,
                chassis::resetPose,
                chassis::getCurrentSpeeds,
                chassis::setTargetSpeeds,
                new PIDController(3.5, 0.0, 0.15),
                new PIDController(6.0, 0.0, 0.3),
                new PIDController(4.0, 0.0, 0.0))
            .withDefaultShouldFlip();
    return Commands.defer(() -> builder.build(path), Set.of(chassis));
  }

  /** Wraps one {@link FollowPathV2} instance inside {@link Chassis#followHighRate} at 100 Hz. */
  private Command buildHighRate(Path path, boolean resetPose) {
    return Commands.defer(
        () -> {
          AtomicReference<ChassisState> latestState = new AtomicReference<>();
          AtomicReference<ChassisSpeeds> latestOutput = new AtomicReference<>(new ChassisSpeeds());
          AtomicBoolean initialized = new AtomicBoolean(false);
          AtomicBoolean finished = new AtomicBoolean(false);

          FollowPathV2.Builder builder =
              new FollowPathV2.Builder(
                      DriveType.SWERVE,
                      chassis,
                      () -> {
                        ChassisState s = latestState.get();
                        return s != null ? s.pose() : chassis.getEstimatedPose();
                      },
                      chassis::resetPose,
                      () -> {
                        ChassisState s = latestState.get();
                        return s != null ? s.measuredSpeeds() : chassis.getCurrentSpeeds();
                      },
                      latestOutput::set,
                      new PIDController(3.5, 0.0, 0.15, kHighRatePeriodSec),
                      new PIDController(6.0, 0.0, 0.3, kHighRatePeriodSec),
                      new PIDController(4.0, 0.0, 0.0, kHighRatePeriodSec))
                  .withDefaultShouldFlip();

          FollowPathV2 cmd = resetPose ? builder.build(path).withPoseReset() : builder.build(path);

          return chassis
              .followHighRate(
                  state -> {
                    latestState.set(state);
                    if (initialized.compareAndSet(false, true)) {
                      cmd.initialize();
                    }
                    cmd.execute();
                    if (cmd.isFinished()) {
                      finished.set(true);
                      return HighRateChassisController.ControlOutput.of(new ChassisSpeeds());
                    }
                    return HighRateChassisController.ControlOutput.of(latestOutput.get());
                  })
              .until(finished::get)
              .finallyDo(
                  interrupted -> {
                    if (initialized.get()) {
                      cmd.end(interrupted);
                    }
                  });
        },
        Set.of(chassis));
  }
}
