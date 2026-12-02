// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.Path;
import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.PIDController;

/**
 * Hands the chassis to BLine and builds the commands that follow its paths.
 *
 * <p>This is robot code. OvertureLib does not know BLine exists, so this class is the only place
 * the two meet. Build one of these in RobotContainer and ask it for every path command.
 */
public final class BLinePaths {
  private final Chassis chassis;
  private final FollowPathV2.Builder builder;

  /**
   * Wires BLine to the chassis.
   *
   * @param chassis the drivetrain BLine will drive
   */
  public BLinePaths(Chassis chassis) {
    this.chassis = chassis;

    builder =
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
  }

  /**
   * Follows a path from wherever the robot believes it is.
   *
   * @param pathName the path file in deploy/autos/paths, without the .json
   * @return the command
   */
  public Command follow(String pathName) {
    Path path = new Path(pathName);
    return Commands.defer(() -> builder.build(path), Set.of(chassis));
  }

  /**
   * Places the robot at the start of a path, then follows it. For the first path of an auto.
   *
   * @param pathName the path file in deploy/autos/paths, without the .json
   * @return the command
   */
  public Command resetAndFollow(String pathName) {
    Path path = new Path(pathName);
    return Commands.defer(() -> builder.build(path).withPoseReset(), Set.of(chassis));
  }
}
