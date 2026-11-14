// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Vision;

import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.vision.AprilTags;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;

/**
 * Shelby's two Limelights, from FRC-Shelby-2026OS, as an example of feeding a chassis with {@link
 * AprilTags}.
 *
 * <p>Each camera is its own AprilTags subsystem. Building one is all it takes: it registers itself
 * with the command scheduler and adds its measurements to the chassis every loop. The switch for
 * tuning a camera while disabled needs no code here: it is /Vision/ThrottleWhenDisabled on the
 * dashboard.
 */
public class Vision {
  public Vision(SwerveChassis chassis) {
    Field tagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

    // Name, then where the camera sits: x, y, z in inches and pitch in degrees. Both face
    // backwards.
    new AprilTags(
        tagLayout, chassis, limelight("limelight-left", -13.659907, 1.7318223, 14.785706, -15.0));
    new AprilTags(
        tagLayout, chassis, limelight("limelight-right", -13.463993, -1.732177, 14.999332, -30.0));
  }

  // Everything the two cameras share, so each one above is a single line
  private static AprilTags.Config limelight(
      String name, double xInches, double yInches, double zInches, double pitchDegrees) {
    Transform3d cameraToRobot =
        new Transform3d(
            Units.inchesToMeters(xInches),
            Units.inchesToMeters(yInches),
            Units.inchesToMeters(zInches),
            new Rotation3d(0.0, Units.degreesToRadians(pitchDegrees), Math.PI));

    AprilTags.Config config = new AprilTags.Config();
    config.backend = AprilTags.VisionBackend.Limelight;
    config.cameraName = name;
    config.multiTagStdDevs = new double[] {0.5, 0.5, 0.5};
    config.yawCorrectionThreshold = 10.0;
    config.cameraToRobotSupplier = () -> cameraToRobot;
    return config;
  }
}
