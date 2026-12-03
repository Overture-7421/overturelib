// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.tunables.ComplexTunable;
import com.overture.lib.tunables.TunableConfig;
import com.overture.lib.tunables.TunableOption;
import com.overture.lib.tunables.TunableRegistry;
import com.overture.lib.tunables.TunableTable;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

/**
 * Alliance-aware 2D field-oriented swerve dodge controlled by {@code RB} + 2D Right Stick, keeping
 * Left-Stick translation completely uninterrupted:
 *
 * <ul>
 *   <li><b>Field-Oriented Direction:</b> Flicking the Right Stick in any 2D direction dodges toward
 *       that exact side of the robot's current travel line on the field (working identically on
 *       both Blue and Red alliances and for any travel angle).
 *   <li><b>Flick Strength -&gt; Lateral Dodge Width:</b> Peak Right-Stick deflection scales peak
 *       lateral offset from {@link Config#minDodgeMeters} ({@code 0.42 m}) up to {@link
 *       Config#maxDodgeMeters} ({@code 1.20 m}).
 *   <li><b>Lane Change vs Full {@code 180 deg} Line Return:</b> Releasing {@code RB} mid-arc stops
 *       the dodge immediately (allowing a quick lane change at the apex), whereas keeping {@code
 *       RB} held completes the {@code 180 deg} dodging arc and smoothly returns the robot to the
 *       exact same line it was following.
 *   <li><b>Chained &amp; Cancelable:</b> While {@code RB} stays held, subsequent Right-Stick flicks
 *       either chain a new dodge after completion or immediately cancel an in-progress arc to cut
 *       in the new direction.
 * </ul>
 */
public final class SwerveDodge {
  /** Telemetry state published at {@code /Swerve/Chassis/Dodge/Archetype}. */
  public enum Archetype {
    NONE,
    MATADOR_CUT
  }

  /** Live-tunable parameters for {@link SwerveDodge}. */
  public static final class Config implements ComplexTunable {
    /** Lateral dodge distance for a light Right-Stick flick just above threshold (meters). */
    public double minDodgeMeters = 0.42;

    /** Lateral dodge distance for a full-deflection Right-Stick flick (meters). */
    public double maxDodgeMeters = 1.20;

    /** Fraction of max module speed used for forward progress along the travel line. */
    public double forwardSpeedFraction = 0.80;

    /** Normalized 2D Right-Stick deflection above which {@code RB} triggers a dodge. */
    public double triggerFlickFraction = 0.14;

    /** Effective lateral acceleration budget used to size physical arc duration (m/s^2). */
    public double lateralAccelBudgetMps2 = 7.6;

    /** Safety timeout for an active dodge arc if physically blocked (seconds). */
    public double maxWhipDurationSeconds = 2.25;

    /** Standard FRC field width used only as a dead-parallel tie-breaker (meters). */
    public double fieldWidthMeters = 8.07;

    @Override
    public String getTunableType() {
      return "SwerveDodge";
    }

    @Override
    public void publishTunable(TunableTable table) {
      TunableConfig cfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
      table.publishDouble(
          "MinDodgeMeters",
          () -> minDodgeMeters,
          v -> {
            if (Double.isFinite(v)) minDodgeMeters = MathUtil.clamp(v, 0.15, 1.50);
          },
          cfg);
      table.publishDouble(
          "MaxDodgeMeters",
          () -> maxDodgeMeters,
          v -> {
            if (Double.isFinite(v)) maxDodgeMeters = MathUtil.clamp(v, 0.35, 2.50);
          },
          cfg);
      table.publishDouble(
          "ForwardSpeedFraction",
          () -> forwardSpeedFraction,
          v -> {
            if (Double.isFinite(v)) forwardSpeedFraction = MathUtil.clamp(v, 0.25, 1.0);
          },
          cfg);
      table.publishDouble(
          "TriggerFlickFraction",
          () -> triggerFlickFraction,
          v -> {
            if (Double.isFinite(v)) triggerFlickFraction = MathUtil.clamp(v, 0.05, 0.65);
          },
          cfg);
      table.publishDouble(
          "LateralAccelBudgetMps2",
          () -> lateralAccelBudgetMps2,
          v -> {
            if (Double.isFinite(v)) lateralAccelBudgetMps2 = MathUtil.clamp(v, 3.0, 14.0);
          },
          cfg);
    }
  }

  private enum Phase {
    IDLE,
    ARMED,
    WHIP,
    WAIT_NEUTRAL
  }

  private SwerveDodge() {}

  /**
   * Output of one dodge evaluation step.
   *
   * @param fulcrumSpeedsRobot desired robot-relative speeds
   * @param centerOfRotationRobot active robot-frame fulcrum offset in meters
   * @param rumbleIntensity controller rumble feedback in {@code [0, 1]}
   * @param archetype active move archetype ({@link Archetype#MATADOR_CUT} while arcing)
   * @param finished true once {@code RB} is released and the dodge session ends
   */
  public record DodgeStep(
      ChassisSpeeds fulcrumSpeedsRobot,
      Translation2d centerOfRotationRobot,
      double rumbleIntensity,
      Archetype archetype,
      boolean finished) {}

  /** Hardware-free trajectory and state machine driving {@link SwerveDodge}. */
  public static final class Engine {
    private static final double kCoastMotionThresholdMps = 0.40;
    private static final double kLateralKp = 6.5;
    private static final double kHeadingKp = 7.5;

    private final double maxModuleSpeedMps;
    private final Config cfg;

    private Phase phase = Phase.IDLE;
    private boolean flickReleased = false;
    private boolean movingAlongLine = true;
    private Translation2d triggerFlickDir = new Translation2d(0.0, 1.0);
    private double peakFlickFrac = 0.0;
    private double targetOffsetMeters = 0.0;
    private double arcDurationSeconds = 1.0;
    private double spinSign = -1.0;

    private Translation2d originField = Translation2d.kZero;
    private Translation2d lineDirField = new Translation2d(1.0, 0.0);
    private Translation2d dodgeDirField = new Translation2d(0.0, 1.0);
    private double baseForwardSpeedMps = 0.0;
    private Rotation2d startHeading = Rotation2d.kZero;
    private Rotation2d lastHeading = Rotation2d.kZero;
    private double unwrappedYawRad = 0.0;
    private double phi = 0.0;
    private double whipElapsedSeconds = 0.0;

    public Engine(Translation2d[] moduleLocations, double maxModuleSpeedMps, Config config) {
      Objects.requireNonNull(moduleLocations, "moduleLocations");
      this.maxModuleSpeedMps = Math.max(0.5, maxModuleSpeedMps);
      this.cfg = Objects.requireNonNull(config, "config");
    }

    /** Arms dodge mode while {@code RB} is held; each Right-Stick flick triggers a dodge arc. */
    public void start(Rotation2d currentHeading) {
      phase = Phase.ARMED;
      flickReleased = false;
      peakFlickFrac = 0.0;
      phi = 0.0;
      unwrappedYawRad = 0.0;
      whipElapsedSeconds = 0.0;
      startHeading = Objects.requireNonNull(currentHeading, "currentHeading");
      lastHeading = currentHeading;
    }

    public void cancel() {
      phase = Phase.IDLE;
    }

    public boolean isFinished() {
      return phase == Phase.IDLE;
    }

    public Archetype getArchetype() {
      return phase == Phase.WHIP ? Archetype.MATADOR_CUT : Archetype.NONE;
    }

    public DodgeStep step(
        ChassisSpeeds driverDesiredRobot,
        Translation2d fieldFlickStick,
        ChassisState state,
        boolean buttonHeld) {
      if (!buttonHeld || phase == Phase.IDLE) {
        phase = Phase.IDLE;
        ChassisSpeeds pass =
            new ChassisSpeeds(
                driverDesiredRobot.vxMetersPerSecond,
                driverDesiredRobot.vyMetersPerSecond,
                driverDesiredRobot.omegaRadiansPerSecond);
        return new DodgeStep(pass, Translation2d.kZero, 0.0, Archetype.NONE, true);
      }

      // While RB is held and no arc is active, pass Left-Stick translation straight through while
      // suppressing teleop Right-Stick spin so 2D Right Stick acts purely as the dodge input.
      ChassisSpeeds armedPass =
          new ChassisSpeeds(
              driverDesiredRobot.vxMetersPerSecond, driverDesiredRobot.vyMetersPerSecond, 0.0);

      Rotation2d heading = state.pose().getRotation();
      double dt = state.dtSeconds();
      double rawNorm = fieldFlickStick.getNorm();
      double flickMag = MathUtil.clamp(rawNorm, 0.0, 1.0);
      Translation2d unitFlick = rawNorm > 1e-4 ? fieldFlickStick.div(rawNorm) : Translation2d.kZero;
      double trig = MathUtil.clamp(cfg.triggerFlickFraction, 0.05, 0.65);
      double rearm = 0.65 * trig;

      if (phase == Phase.WAIT_NEUTRAL) {
        boolean centered = flickMag <= rearm;
        boolean redirected = flickMag >= trig && dot(unitFlick, triggerFlickDir) < 0.35;
        if (centered || redirected) {
          phase = Phase.ARMED;
        } else {
          return new DodgeStep(armedPass, Translation2d.kZero, 0.0, Archetype.NONE, false);
        }
      }

      boolean justTriggered = false;
      if (phase == Phase.ARMED) {
        if (flickMag >= trig && rawNorm > 1e-4) {
          startWhip(driverDesiredRobot, unitFlick, flickMag, state);
          justTriggered = true;
        } else {
          return new DodgeStep(armedPass, Translation2d.kZero, 0.0, Archetype.NONE, false);
        }
      } else if (phase == Phase.WHIP) {
        if (flickMag <= rearm) {
          flickReleased = true;
        }
        boolean redirectedFlick =
            flickMag >= trig && rawNorm > 1e-4 && dot(unitFlick, triggerFlickDir) < 0.35;
        boolean sameDirReflick = flickReleased && flickMag >= trig && rawNorm > 1e-4;
        if (redirectedFlick || sameDirReflick) {
          // Subsequent flick cancels the active dodge immediately and starts a fresh one!
          startWhip(driverDesiredRobot, unitFlick, flickMag, state);
          justTriggered = true;
        }
      }

      double endPhi = movingAlongLine ? Math.PI : (0.5 * Math.PI);
      if (!justTriggered) {
        double dYaw = MathUtil.angleModulus(heading.minus(lastHeading).getRadians());
        unwrappedYawRad += dYaw;
        lastHeading = heading;

        if (!flickReleased && flickMag > peakFlickFrac && dot(unitFlick, triggerFlickDir) >= 0.35) {
          peakFlickFrac = flickMag;
          updateArcTargetFromPeakFlick();
        }
      }

      double phiDot = endPhi / Math.max(0.25, arcDurationSeconds);
      phi = Math.min(endPhi, phi + phiDot * dt);
      whipElapsedSeconds += dt;

      double sinPhi = Math.sin(phi);
      double latRef = targetOffsetMeters * sinPhi * sinPhi;
      boolean arcInFlight = phi < endPhi - 1e-6;
      double vLatFf = arcInFlight ? (targetOffsetMeters * phiDot * Math.sin(2.0 * phi)) : 0.0;
      double aLatFf =
          arcInFlight ? (2.0 * targetOffsetMeters * phiDot * phiDot * Math.cos(2.0 * phi)) : 0.0;
      double endTaper = MathUtil.clamp((endPhi - phi) / (0.15 * endPhi), 0.0, 1.0);

      Translation2d rel = state.pose().getTranslation().minus(originField);
      double latPos = dot(rel, dodgeDirField);
      double latErr = latRef - latPos;
      double vLatCmd =
          MathUtil.clamp(
              vLatFf + 0.045 * endTaper * aLatFf + kLateralKp * latErr,
              -0.92 * maxModuleSpeedMps,
              0.92 * maxModuleSpeedMps);

      double vFwdCmd;
      if (movingAlongLine) {
        double latFrac = MathUtil.clamp(Math.abs(vLatCmd) / maxModuleSpeedMps, 0.0, 0.88);
        vFwdCmd = baseForwardSpeedMps * Math.sqrt(Math.max(0.20, 1.0 - 0.70 * latFrac * latFrac));
      } else {
        double fwdPos = dot(rel, lineDirField);
        vFwdCmd = MathUtil.clamp(-4.0 * fwdPos, -1.5, 1.5);
      }

      double targetYawSweep = movingAlongLine ? Math.PI : (0.5 * Math.PI);
      double progress = MathUtil.clamp(phi / endPhi, 0.0, 1.0);
      double targetYawRad = spinSign * targetYawSweep * 0.5 * (1.0 - Math.cos(Math.PI * progress));
      double omegaFf =
          arcInFlight
              ? (spinSign
                  * targetYawSweep
                  * 0.5
                  * (Math.PI / endPhi)
                  * phiDot
                  * Math.sin(Math.PI * progress))
              : 0.0;
      double yawErr = targetYawRad - unwrappedYawRad;
      double omegaCmd = omegaFf + kHeadingKp * yawErr;

      ChassisSpeeds meas = state.measuredSpeeds();
      boolean stalled =
          Math.abs(meas.omegaRadiansPerSecond) < 0.5
              && Math.hypot(meas.vxMetersPerSecond, meas.vyMetersPerSecond) < 0.35;
      boolean wedged =
          whipElapsedSeconds >= 0.45
              && Math.abs(latPos) < 0.08
              && Math.abs(unwrappedYawRad) < 0.15
              && stalled;
      boolean settledAtEnd =
          !arcInFlight && Math.abs(latErr) < 0.05 && Math.abs(yawErr) < Units.degreesToRadians(6.0);
      boolean settleTimeout = whipElapsedSeconds >= arcDurationSeconds + 0.24;
      boolean hardTimeout = whipElapsedSeconds >= cfg.maxWhipDurationSeconds;
      if (settledAtEnd || settleTimeout || wedged || hardTimeout) {
        phase = (flickReleased || flickMag <= rearm) ? Phase.ARMED : Phase.WAIT_NEUTRAL;
        return new DodgeStep(armedPass, Translation2d.kZero, 0.0, Archetype.NONE, false);
      }

      double rumbleLevel = whipElapsedSeconds < 0.09 ? 0.85 : 0.35;
      double vxField = vFwdCmd * lineDirField.getX() + vLatCmd * dodgeDirField.getX();
      double vyField = vFwdCmd * lineDirField.getY() + vLatCmd * dodgeDirField.getY();
      ChassisSpeeds cmdRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(vxField, vyField, omegaCmd, heading);
      return new DodgeStep(
          cmdRobot, Translation2d.kZero, rumbleLevel, Archetype.MATADOR_CUT, false);
    }

    private void startWhip(
        ChassisSpeeds desiredRobot,
        Translation2d unitFlickField,
        double flickMag,
        ChassisState state) {
      Rotation2d heading = state.pose().getRotation();
      phase = Phase.WHIP;
      flickReleased = false;
      triggerFlickDir = unitFlickField;
      peakFlickFrac = flickMag;
      originField = state.pose().getTranslation();
      startHeading = heading;
      lastHeading = heading;
      unwrappedYawRad = 0.0;
      phi = 0.0;
      whipElapsedSeconds = 0.0;

      ChassisSpeeds stickField = ChassisSpeeds.fromRobotRelativeSpeeds(desiredRobot, heading);
      double stickSpd = Math.hypot(stickField.vxMetersPerSecond, stickField.vyMetersPerSecond);
      ChassisSpeeds measField =
          ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
      double measSpd = Math.hypot(measField.vxMetersPerSecond, measField.vyMetersPerSecond);

      if (stickSpd >= 0.25 || measSpd >= kCoastMotionThresholdMps) {
        movingAlongLine = true;
        double fx;
        double fy;
        if (stickSpd >= 0.25) {
          fx = stickField.vxMetersPerSecond / stickSpd;
          fy = stickField.vyMetersPerSecond / stickSpd;
        } else {
          fx = measField.vxMetersPerSecond / measSpd;
          fy = measField.vyMetersPerSecond / measSpd;
        }
        lineDirField = new Translation2d(fx, fy);

        double nx = -fy;
        double ny = fx;
        double proj = unitFlickField.getX() * nx + unitFlickField.getY() * ny;
        double jukeLeft;
        if (Math.abs(proj) > 0.08) {
          jukeLeft = Math.signum(proj);
        } else {
          double toCenterY = (0.5 * cfg.fieldWidthMeters) - originField.getY();
          jukeLeft = (ny * toCenterY >= 0.0) ? 1.0 : -1.0;
        }
        dodgeDirField = new Translation2d(jukeLeft * nx, jukeLeft * ny);
        spinSign = -jukeLeft;

        double entryFwd = measField.vxMetersPerSecond * fx + measField.vyMetersPerSecond * fy;
        double stickFwd = stickField.vxMetersPerSecond * fx + stickField.vyMetersPerSecond * fy;
        baseForwardSpeedMps =
            MathUtil.clamp(
                Math.max(entryFwd, stickFwd),
                0.50 * maxModuleSpeedMps,
                cfg.forwardSpeedFraction * maxModuleSpeedMps);
      } else {
        movingAlongLine = false;
        dodgeDirField = unitFlickField;
        lineDirField = new Translation2d(unitFlickField.getY(), -unitFlickField.getX());
        spinSign = -1.0;
        baseForwardSpeedMps = 0.0;
      }

      updateArcTargetFromPeakFlick();
    }

    private void updateArcTargetFromPeakFlick() {
      double trig = MathUtil.clamp(cfg.triggerFlickFraction, 0.05, 0.65);
      double normMag =
          MathUtil.clamp((peakFlickFrac - trig) / Math.max(0.05, 0.92 - trig), 0.0, 1.0);
      double minH = Math.min(cfg.minDodgeMeters, cfg.maxDodgeMeters);
      double maxH = Math.max(cfg.minDodgeMeters, cfg.maxDodgeMeters);
      targetOffsetMeters = minH + normMag * (maxH - minH);

      double accel = Math.max(3.0, cfg.lateralAccelBudgetMps2);
      double halfDuration =
          Math.max(
              2.05 * Math.sqrt(targetOffsetMeters / accel),
              (Math.PI * targetOffsetMeters) / (1.55 * maxModuleSpeedMps));
      arcDurationSeconds = movingAlongLine ? (2.0 * halfDuration) : halfDuration;
    }

    private static double dot(Translation2d a, Translation2d b) {
      return a.getX() * b.getX() + a.getY() * b.getY();
    }
  }

  /**
   * Builds a 2D field-oriented dodge command (bind with {@code button.onTrue(...)}).
   *
   * @param chassis swerve chassis
   * @param holdButton supplier returning true while the dodge button remains held
   * @param fieldFlickSupplier alliance-aware 2D field-oriented right-stick vector in {@code [-1,
   *     1]^2}
   * @param rumbleOutput optional haptic feedback consumer in {@code [0, 1]} (nullable)
   * @param config dodge tuning parameters
   * @return dodge command active while {@code holdButton} remains held
   */
  public static Command createCommand(
      SwerveChassis chassis,
      BooleanSupplier holdButton,
      Supplier<Translation2d> fieldFlickSupplier,
      DoubleConsumer rumbleOutput,
      Config config) {
    Objects.requireNonNull(chassis, "chassis");
    Objects.requireNonNull(holdButton, "holdButton");
    Objects.requireNonNull(fieldFlickSupplier, "fieldFlickSupplier");
    Objects.requireNonNull(config, "config");

    TunableRegistry.remove("/Swerve/Chassis/Dodge");
    Tunables.publish("/Swerve/Chassis/Dodge", config);
    return new DodgeCommand(
        chassis,
        holdButton,
        fieldFlickSupplier,
        rumbleOutput != null ? rumbleOutput : v -> {},
        config);
  }

  private static final class DodgeCommand extends Command {
    private final SwerveChassis chassis;
    private final BooleanSupplier holdButton;
    private final Supplier<Translation2d> fieldFlickSupplier;
    private final DoubleConsumer rumble;
    private final Engine engine;
    private boolean wasHeld = false;

    DodgeCommand(
        SwerveChassis chassis,
        BooleanSupplier holdButton,
        Supplier<Translation2d> fieldFlickSupplier,
        DoubleConsumer rumble,
        Config cfg) {
      this.chassis = chassis;
      this.holdButton = holdButton;
      this.fieldFlickSupplier = fieldFlickSupplier;
      this.rumble = rumble;
      this.engine =
          new Engine(chassis.getProfile().moduleLocations(), chassis.getMaxModuleSpeed(), cfg);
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
        Logging.logString("/Swerve/Chassis/Dodge/Archetype", "NONE", Logging.Destination.BOTH);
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
            DodgeStep s =
                engine.step(desired, fieldFlickSupplier.get(), state, holdButton.getAsBoolean());
            desired.vxMetersPerSecond = s.fulcrumSpeedsRobot().vxMetersPerSecond;
            desired.vyMetersPerSecond = s.fulcrumSpeedsRobot().vyMetersPerSecond;
            desired.omegaRadiansPerSecond = s.fulcrumSpeedsRobot().omegaRadiansPerSecond;
            chassis.setCenterOfRotation(s.centerOfRotationRobot());
            rumble.accept(s.rumbleIntensity());
            Logging.logString(
                "/Swerve/Chassis/Dodge/Archetype", s.archetype().name(), Logging.Destination.BOTH);
          });
    }

    @Override
    public void end(boolean interrupted) {
      wasHeld = false;
      engine.cancel();
      rumble.accept(0.0);
      Logging.logString("/Swerve/Chassis/Dodge/Archetype", "NONE", Logging.Destination.BOTH);
    }

    @Override
    public boolean isFinished() {
      return engine.isFinished();
    }
  }
}
