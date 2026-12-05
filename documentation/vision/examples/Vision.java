// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Vision;

import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.vision.CameraConfig;
import com.overture.lib.subsystems.vision.CameraKind;
import com.overture.lib.subsystems.vision.LimelightModel;
import com.overture.lib.subsystems.vision.OverVision;
import com.overture.lib.subsystems.vision.SingleTagStrategy;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import java.util.List;

/**
 * Shelby's two rear-facing Limelights (from FRC-Shelby-2026OS) plus an example PhotonVision camera,
 * managed together by a single {@link OverVision} subsystem.
 *
 * <p>Building one {@link OverVision} registers it with the command scheduler and feeds measurements
 * from every camera to the chassis in timestamp order each loop. The switch for tuning Limelight
 * exposure while disabled needs no code here: it is {@code /Vision/ThrottleWhenDisabled} on the
 * dashboard.
 */
public class Vision {
  private final OverVision vision;

  public Vision(SwerveChassis chassis) {
    AprilTagFieldLayout tagLayout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    OverVision.Defaults defaults = new OverVision.Defaults();
    defaults.yawCorrectionThresholdDegrees = 10.0;

    List<CameraConfig> cameras =
        List.of(
            limelight("limelight-left", -13.659907, 1.7318223, 14.785706, -15.0),
            limelight("limelight-right", -13.463993, -1.732177, 14.999332, -30.0)
            // Example PhotonVision camera using gyro-assisted trig-solve on single tags:
            // , photon("camFront", 12.0, 0.0, 10.5, -20.0, 0.0)
            );

    vision = new OverVision(tagLayout, chassis, defaults, cameras);
  }

  public OverVision getVision() {
    return vision;
  }

  private static CameraConfig limelight(
      String name, double xInches, double yInches, double zInches, double pitchDegrees) {
    Transform3d robotToCamera =
        new Transform3d(
            Units.inchesToMeters(xInches),
            Units.inchesToMeters(yInches),
            Units.inchesToMeters(zInches),
            new Rotation3d(0.0, Units.degreesToRadians(pitchDegrees), Math.PI));

    return new CameraConfig(name, CameraKind.LIMELIGHT, robotToCamera)
        .withLimelightModel(LimelightModel.LL3G);
  }

  @SuppressWarnings("unused")
  private static CameraConfig photon(
      String name,
      double xInches,
      double yInches,
      double zInches,
      double pitchDegrees,
      double yawDegrees) {
    Transform3d robotToCamera =
        new Transform3d(
            Units.inchesToMeters(xInches),
            Units.inchesToMeters(yInches),
            Units.inchesToMeters(zInches),
            new Rotation3d(
                0.0, Units.degreesToRadians(pitchDegrees), Units.degreesToRadians(yawDegrees)));

    return new CameraConfig(name, CameraKind.PHOTON_VISION, robotToCamera)
        .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE);
  }
}
