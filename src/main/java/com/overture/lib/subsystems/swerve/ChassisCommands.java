// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Package-private command and SysId routine factories owned by {@link SwerveChassis}. */
final class ChassisCommands {
  private static final String[] kModuleLogNames = {
    "frontLeft", "frontRight", "backLeft", "backRight"
  };

  /** Utility class; not instantiable. */
  private ChassisCommands() {}

  /**
   * Builds the WPILib drive SysId routine bound to {@code chassis} and {@code ioInputs}.
   *
   * @param chassis owning swerve chassis subsystem
   * @param ioInputs shared sensor snapshot populated each periodic tick
   * @return configured drive {@link SysIdRoutine}
   */
  static SysIdRoutine createDriveSysIdRoutine(SwerveChassis chassis, DrivetrainIO.Inputs ioInputs) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(),
        new SysIdRoutine.Mechanism(
            volts -> chassis.sysIdVoltage(volts.in(Volts)),
            log -> {
              for (int i = 0; i < 4; i++) {
                log.motor(kModuleLogNames[i])
                    .voltage(Volts.of(ioInputs.driveVoltagesV[i]))
                    .linearPosition(Meters.of(ioInputs.modulePositions[i].distanceMeters))
                    .linearVelocity(
                        MetersPerSecond.of(ioInputs.moduleStates[i].speedMetersPerSecond));
              }
            },
            chassis));
  }

  /**
   * Builds the WPILib steer SysId routine bound to {@code chassis} and {@code ioInputs}.
   *
   * @param chassis owning swerve chassis subsystem
   * @param ioInputs shared sensor snapshot populated each periodic tick
   * @return configured steer {@link SysIdRoutine}
   */
  static SysIdRoutine createSteerSysIdRoutine(SwerveChassis chassis, DrivetrainIO.Inputs ioInputs) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(),
        new SysIdRoutine.Mechanism(
            volts -> chassis.steerSysIdVoltage(volts.in(Volts)),
            log -> {
              for (int i = 0; i < 4; i++) {
                log.motor(kModuleLogNames[i] + "Steer")
                    .voltage(Volts.of(ioInputs.turnVoltagesV[i]))
                    .angularPosition(Radians.of(ioInputs.modulePositions[i].angle.getRadians()))
                    .angularVelocity(RadiansPerSecond.of(ioInputs.turnVelocitiesRadPerSec[i]));
              }
            },
            chassis));
  }

  /**
   * Wraps a steer SysId test command with safe {@code characterizing} state toggling.
   *
   * @param chassis target swerve chassis
   * @param setCharacterizing callback toggling the chassis's characterizing bypass flag
   * @param sysIdCommand underlying quasistatic or dynamic steer SysId command
   * @return sequenced steer SysId command
   */
  static Command wrapSteerSysIdCommand(
      SwerveChassis chassis, Consumer<Boolean> setCharacterizing, Command sysIdCommand) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  setCharacterizing.accept(true);
                  chassis.steerSysIdVoltage(0.0);
                }),
            sysIdCommand)
        .finallyDo(
            () -> {
              chassis.steerSysIdVoltage(0.0);
              setCharacterizing.accept(false);
            });
  }

  /**
   * Builds an instant command resetting chassis heading away from the active alliance wall.
   *
   * @param chassis target swerve chassis
   * @return heading reset command
   */
  static Command resetHeadingCommand(SwerveChassis chassis) {
    return Commands.runOnce(
        () -> chassis.resetHeading(UtilityFunctions.isRedAlliance() ? 180.0 : 0.0));
  }

  /**
   * Builds a non-requiring command holding a fixed off-center pivot point while scheduled.
   *
   * @param chassis target swerve chassis
   * @param centerOfRotationMeters pivot offset in robot frame, in meters
   * @return pivot-hold command
   */
  static Command pivotAround(SwerveChassis chassis, Translation2d centerOfRotationMeters) {
    Objects.requireNonNull(centerOfRotationMeters, "centerOfRotationMeters");
    return Commands.run(() -> chassis.setCenterOfRotation(centerOfRotationMeters));
  }

  /**
   * Builds a non-requiring command asserting a dynamic off-center pivot point each tick.
   *
   * @param chassis target swerve chassis
   * @param centerOfRotationSupplier supplier returning pivot offset in robot meters
   * @return dynamic pivot command
   */
  static Command pivotAround(
      SwerveChassis chassis, Supplier<Translation2d> centerOfRotationSupplier) {
    Objects.requireNonNull(centerOfRotationSupplier, "centerOfRotationSupplier");
    return Commands.run(() -> chassis.setCenterOfRotation(centerOfRotationSupplier.get()));
  }

  /**
   * Builds a chassis-requiring field-relative teleop drive command with spin-skew compensation.
   *
   * @param chassis target swerve chassis
   * @param vxMps field-relative X velocity supplier, in m/s
   * @param vyMps field-relative Y velocity supplier, in m/s
   * @param omegaRadPerSec angular velocity supplier, in rad/s
   * @return field-relative drive command
   */
  static Command driveFieldRelative(
      SwerveChassis chassis,
      DoubleSupplier vxMps,
      DoubleSupplier vyMps,
      DoubleSupplier omegaRadPerSec) {
    return chassis.run(
        () -> {
          ChassisSpeeds robotRel =
              chassis.fieldToRobotRelative(
                  new ChassisSpeeds(
                      vxMps.getAsDouble(), vyMps.getAsDouble(), omegaRadPerSec.getAsDouble()));
          chassis.setTargetSpeeds(robotRel);
        });
  }

  /**
   * Builds a chassis-requiring command locking wheels in a 45-degree defensive X pattern.
   *
   * @param chassis target swerve chassis
   * @return X-mode hold command
   */
  static Command holdXMode(SwerveChassis chassis) {
    return chassis.run(chassis::requestXMode);
  }

  /**
   * Builds a non-requiring heading-lock {@link SpeedModifier} command with rate feedforward.
   *
   * @param chassis target swerve chassis
   * @param targetHeading desired field-relative heading supplier
   * @param targetOmegaFeedforwardRadPerSec target heading rate feedforward supplier, in rad/s
   * @return heading-lock command
   */
  static Command aimAt(
      SwerveChassis chassis,
      Supplier<Rotation2d> targetHeading,
      DoubleSupplier targetOmegaFeedforwardRadPerSec) {
    return Commands.run(
        () ->
            chassis.addSpeedModifier(
                (desired, state) ->
                    desired.omegaRadiansPerSecond =
                        chassis.calculateHeadingOmega(
                            state,
                            targetHeading.get(),
                            targetOmegaFeedforwardRadPerSec.getAsDouble(),
                            0.0)));
  }

  /**
   * Builds a non-requiring point-aiming {@link SpeedModifier} command with velocity/accel lead.
   *
   * @param chassis target swerve chassis
   * @param fieldTargetMeters target field coordinates supplier, in meters
   * @param robotFaceOffset heading offset for the aiming robot face
   * @return point-aiming command
   */
  static Command aimAtPoint(
      SwerveChassis chassis,
      Supplier<Translation2d> fieldTargetMeters,
      Rotation2d robotFaceOffset) {
    Objects.requireNonNull(fieldTargetMeters, "fieldTargetMeters");
    Objects.requireNonNull(robotFaceOffset, "robotFaceOffset");
    return Commands.run(
        () ->
            chassis.addSpeedModifier(
                (desired, state) ->
                    desired.omegaRadiansPerSecond =
                        chassis.calculateAimPointOmega(
                            state, fieldTargetMeters.get(), robotFaceOffset)));
  }

  /**
   * Builds a non-requiring translation-speed scaling {@link SpeedModifier} command.
   *
   * @param chassis target swerve chassis
   * @param translationScale multiplier applied to robot-frame X/Y velocity
   * @return slow-mode scaling command
   */
  static Command scaleSpeed(SwerveChassis chassis, double translationScale) {
    return Commands.run(
        () ->
            chassis.addSpeedModifier(
                (desired, state) -> {
                  desired.vxMetersPerSecond *= translationScale;
                  desired.vyMetersPerSecond *= translationScale;
                }));
  }

  /**
   * Wraps a drive SysId test command with wheel straightening, a 0.5 s settle wait, and safe {@code
   * characterizing} state toggling.
   *
   * @param chassis target swerve chassis
   * @param setCharacterizing callback toggling the chassis's characterizing bypass flag
   * @param sysIdCommand underlying quasistatic or dynamic SysId command
   * @return sequenced SysId command
   */
  static Command wrapSysIdCommand(
      SwerveChassis chassis, Consumer<Boolean> setCharacterizing, Command sysIdCommand) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  setCharacterizing.accept(true);
                  chassis.sysIdVoltage(0.0);
                }),
            Commands.waitSeconds(0.5),
            sysIdCommand)
        .finallyDo(
            () -> {
              chassis.sysIdVoltage(0.0);
              setCharacterizing.accept(false);
            });
  }
}
