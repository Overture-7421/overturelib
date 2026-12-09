// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

/**
 * Package-private non-requiring command that layers {@link SwerveDodge.Engine} onto {@link
 * SwerveChassis} via a per-loop {@link SpeedModifier} while the dodge hold button remains pressed.
 */
final class DodgeCommand extends Command {
  private final SwerveChassis chassis;
  private final BooleanSupplier holdButton;
  private final Supplier<Translation2d> fieldFlickSupplier;
  private final DoubleConsumer rumble;
  private final SwerveDodge.Engine engine;
  private boolean wasHeld = false;

  /**
   * Constructs a dodge command bound to {@code chassis}, hold trigger, flick vector, and rumble.
   *
   * @param chassis target swerve chassis
   * @param holdButton supplier returning {@code true} while dodge button stays held
   * @param fieldFlickSupplier 2D field-oriented right-stick vector supplier
   * @param rumble controller rumble output consumer in {@code [0, 1]}
   * @param cfg dodge tuning parameters
   */
  DodgeCommand(
      SwerveChassis chassis,
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumble,
      SwerveDodge.Config cfg) {
    this.chassis = chassis;
    this.holdButton = holdButton;
    this.fieldFlickSupplier = fieldFlickSupplier;
    this.rumble = rumble;
    this.engine = new SwerveDodge.Engine(chassis.getMaxModuleSpeed(), cfg);
  }

  @Override
  public void initialize() {
    wasHeld = holdButton.getAsBoolean();
    engine.start(chassis.getEstimatedPose().getRotation());
  }

  @Override
  public void execute() {
    boolean held = holdButton.getAsBoolean();
    if (!held) {
      wasHeld = false;
      engine.cancel();
      rumble.accept(0.0);
      Logging.logBoolean("/Swerve/Chassis/Dodge/Active", false, Logging.Destination.BOTH);
      return;
    }
    if (!wasHeld && engine.isFinished()) {
      engine.start(chassis.getEstimatedPose().getRotation());
    }
    wasHeld = true;

    if (engine.isFinished()) {
      return;
    }
    chassis.addSpeedModifier(
        (desired, state) -> {
          SwerveDodge.DodgeStep s =
              engine.step(desired, fieldFlickSupplier.get(), state, holdButton.getAsBoolean());
          desired.vxMetersPerSecond = s.speedsRobot().vxMetersPerSecond;
          desired.vyMetersPerSecond = s.speedsRobot().vyMetersPerSecond;
          desired.omegaRadiansPerSecond = s.speedsRobot().omegaRadiansPerSecond;
          rumble.accept(s.rumbleIntensity());
          Logging.logBoolean("/Swerve/Chassis/Dodge/Active", s.active(), Logging.Destination.BOTH);
        });
  }

  @Override
  public void end(boolean interrupted) {
    wasHeld = false;
    engine.cancel();
    rumble.accept(0.0);
    Logging.logBoolean("/Swerve/Chassis/Dodge/Active", false, Logging.Destination.BOTH);
  }

  @Override
  public boolean isFinished() {
    return !holdButton.getAsBoolean() || engine.isFinished();
  }
}
