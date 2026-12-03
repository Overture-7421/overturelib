// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.tunable.TunableTable;
import org.wpilib.tunable.Tunables;

/**
 * Matador Cut corner-pivot swerve dodge controlled by {@code RB} + Right Stick (rotation axis),
 * keeping Left Stick translation completely uninterrupted:
 *
 * <ul>
 *   <li><b>Hold {@code RB} &amp; chain/cancel dodges:</b> Normal Left-Stick driving passes straight
 *       through untouched whenever no arc is active. While {@code RB} remains held, every new Right
 *       Stick flick starts a dodge -- including mid-dodge flicks (releasing &amp; re-flicking, or
 *       snapping to the opposite side), which immediately cancel the current arc and start a new
 *       one.
 *   <li><b>Right Stick Direction -&gt; Dodge Direction &amp; Arc Sweep:</b> Flicking Right Stick
 *       <b>Left</b> ({@code +omega}) dodges <b>Left</b> relative to travel; flicking Right Stick
 *       <b>Right</b> ({@code -omega}) dodges <b>Right</b> relative to travel. Peak Right Stick
 *       deflection scales the swing from {@link Config#minCutAngleRad} ({@code 55 deg} quick
 *       side-step) up to {@link Config#maxCutAngleRad} ({@code 135 deg} full wrap).
 *   <li><b>Hold Ownership:</b> Releasing {@code RB} ends any active dodge immediately.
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
    /** Corner-pivot swing angle for a light Right-Stick nudge/flick (radians). */
    public double minCutAngleRad = Units.degreesToRadians(55.0);

    /** Corner-pivot swing angle for a full-deflection Right-Stick flick/hold (radians). */
    public double maxCutAngleRad = Units.degreesToRadians(135.0);

    /** Peak angular whip rate requested around the corner fulcrum (rad/s). */
    public double whipOmegaRadPerSec = 8.6;

    /** Fulcrum radius scale relative to module location during Matador corner cuts. */
    public double vaultFulcrumScale = 0.80;

    /** Fraction of max module speed used to glide the fulcrum laterally when moving. */
    public double vaultGlideSpeedFraction = 0.52;

    /** Fraction of max module speed used to glide around the corner from standstill/slow roll. */
    public double standstillGlideSpeedFraction = 0.68;

    /** Maximum teleop angular rate used to normalize {@code desired.omega} into {@code [0, 1]}. */
    public double maxDriverOmegaRadPerSec = Units.rotationsToRadians(1.5);

    /** Normalized turn demand above which {@code RB} triggers the Matador Cut. */
    public double triggerTurnFraction = 0.10;

    /** Safety timeout for the active whip phase if wedged against an obstacle (seconds). */
    public double maxWhipDurationSeconds = 1.05;

    @Override
    public String getTunableType() {
      return "SwerveDodge";
    }

    @Override
    public void publishTunable(TunableTable table) {
      TunableConfig cfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
      table.publishDouble(
          "MinCutDegrees",
          () -> Units.radiansToDegrees(minCutAngleRad),
          v -> {
            if (Double.isFinite(v))
              minCutAngleRad = Units.degreesToRadians(Math.clamp(v, 25.0, 110.0));
          },
          cfg);
      table.publishDouble(
          "MaxCutDegrees",
          () -> Units.radiansToDegrees(maxCutAngleRad),
          v -> {
            if (Double.isFinite(v))
              maxCutAngleRad = Units.degreesToRadians(Math.clamp(v, 75.0, 180.0));
          },
          cfg);
      table.publishDouble(
          "WhipOmegaRadPerSec",
          () -> whipOmegaRadPerSec,
          v -> {
            if (Double.isFinite(v)) whipOmegaRadPerSec = Math.clamp(v, 3.0, 12.0);
          },
          cfg);
      table.publishDouble(
          "VaultFulcrumScale",
          () -> vaultFulcrumScale,
          v -> {
            if (Double.isFinite(v)) vaultFulcrumScale = Math.clamp(v, 0.3, 1.5);
          },
          cfg);
      table.publishDouble(
          "VaultGlideSpeedFraction",
          () -> vaultGlideSpeedFraction,
          v -> {
            if (Double.isFinite(v)) vaultGlideSpeedFraction = Math.clamp(v, 0.2, 1.0);
          },
          cfg);
      table.publishDouble(
          "TriggerTurnFraction",
          () -> triggerTurnFraction,
          v -> {
            if (Double.isFinite(v)) triggerTurnFraction = Math.clamp(v, 0.04, 0.50);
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
   * @param fulcrumSpeedsRobot desired robot-relative speeds (at COR if non-zero, else center)
   * @param centerOfRotationRobot active robot-frame fulcrum offset in meters
   * @param rumbleIntensity controller rumble feedback in {@code [0, 1]}
   * @param archetype active move archetype ({@link Archetype#MATADOR_CUT} while arcing)
   * @param finished true once {@code RB} is released and the dodge session ends
   */
  public record DodgeStep(
      ChassisVelocities fulcrumSpeedsRobot,
      Translation2d centerOfRotationRobot,
      double rumbleIntensity,
      Archetype archetype,
      boolean finished) {}

  /** Hardware-free state machine driving {@link SwerveDodge}. */
  public static final class Engine {
    private static final double kApproachMotionThresholdMps = 0.55;

    private final double moduleRadiusMeters;
    private final double maxModuleSpeedMps;
    private final Config cfg;

    private Phase phase = Phase.IDLE;
    private boolean flickReleased = false;
    private double triggerOmegaSign = 1.0;
    private double peakTurnFrac = 0.0;
    private double targetArcRad = 0.0;
    private double spinSign = -1.0;
    private Translation2d latchedFulcrumRobot = Translation2d.ZERO;
    private Translation2d dashDirField = Translation2d.ZERO;
    private double dashSpeedMps = 0.0;
    private double accumulatedArcRad = 0.0;
    private Rotation2d lastHeading = Rotation2d.ZERO;
    private double whipElapsedSeconds = 0.0;

    public Engine(Translation2d[] moduleLocations, double maxModuleSpeedMps, Config config) {
      Objects.requireNonNull(moduleLocations, "moduleLocations");
      double sumR = 0.0;
      for (Translation2d loc : moduleLocations) {
        sumR += loc.getNorm();
      }
      this.moduleRadiusMeters = moduleLocations.length > 0 ? sumR / moduleLocations.length : 0.38;
      this.maxModuleSpeedMps = Math.max(0.5, maxModuleSpeedMps);
      this.cfg = Objects.requireNonNull(config, "config");
    }

    /** Arms dodge mode while {@code RB} is held; each Right-Stick flick triggers a Matador Cut. */
    public void start(Rotation2d currentHeading) {
      phase = Phase.ARMED;
      flickReleased = false;
      peakTurnFrac = 0.0;
      targetArcRad = 0.0;
      accumulatedArcRad = 0.0;
      whipElapsedSeconds = 0.0;
      lastHeading = Objects.requireNonNull(currentHeading, "currentHeading");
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
        ChassisVelocities driverDesiredRobot, ChassisState state, boolean buttonHeld) {
      ChassisVelocities out =
          new ChassisVelocities(
              driverDesiredRobot.vx, driverDesiredRobot.vy, driverDesiredRobot.omega);

      if (!buttonHeld || phase == Phase.IDLE) {
        phase = Phase.IDLE;
        return new DodgeStep(out, Translation2d.ZERO, 0.0, Archetype.NONE, true);
      }

      Rotation2d heading = state.pose().getRotation();
      double dt = state.dtSeconds();
      double maxOmega = Math.max(1.0, cfg.maxDriverOmegaRadPerSec);
      double turnFrac = Math.clamp(Math.abs(out.omega) / maxOmega, 0.0, 1.0);
      double rearmFrac = 0.65 * cfg.triggerTurnFraction;

      if (phase == Phase.WAIT_NEUTRAL) {
        boolean centered = turnFrac <= rearmFrac;
        boolean reversedFlick =
            turnFrac >= cfg.triggerTurnFraction && out.omega * triggerOmegaSign < 0.0;
        if (centered || reversedFlick) {
          phase = Phase.ARMED;
        } else {
          return new DodgeStep(out, Translation2d.ZERO, 0.0, Archetype.NONE, false);
        }
      }

      boolean justTriggered = false;
      if (phase == Phase.ARMED) {
        if (turnFrac >= cfg.triggerTurnFraction && Math.abs(out.omega) > 1e-3) {
          startWhip(out, state, heading, turnFrac);
          justTriggered = true;
        } else {
          // Right Stick is centered: pass Left-Stick driving straight through untouched!
          return new DodgeStep(out, Translation2d.ZERO, 0.0, Archetype.NONE, false);
        }
      } else if (phase == Phase.WHIP) {
        if (turnFrac <= rearmFrac) {
          flickReleased = true;
        }
        boolean oppositeFlick =
            turnFrac >= cfg.triggerTurnFraction && out.omega * triggerOmegaSign < 0.0;
        boolean sameDirReflick =
            flickReleased && turnFrac >= cfg.triggerTurnFraction && Math.abs(out.omega) > 1e-3;
        if (oppositeFlick || sameDirReflick) {
          // Subsequent flick cancels the active dodge immediately and starts a fresh one!
          startWhip(out, state, heading, turnFrac);
          justTriggered = true;
        }
      }

      if (!justTriggered) {
        double dYaw = MathUtil.angleModulus(heading.minus(lastHeading).getRadians());
        accumulatedArcRad += Math.max(0.0, dYaw * spinSign);
        lastHeading = heading;
        whipElapsedSeconds += dt;

        // Rising stroke of the current flick expands target arc smoothly toward maxCutAngleRad.
        if (!flickReleased && out.omega * triggerOmegaSign > 0.0 && turnFrac > peakTurnFrac) {
          peakTurnFrac = turnFrac;
          updateTargetArcFromPeakTurn();
        }
      } else {
        whipElapsedSeconds += dt;
      }

      ChassisVelocities meas = state.measuredSpeeds();
      boolean stalled = Math.abs(meas.omega) < 0.8 && Math.hypot(meas.vx, meas.vy) < 0.45;
      boolean arcReached = accumulatedArcRad >= targetArcRad && whipElapsedSeconds >= 0.12;
      boolean wedged = whipElapsedSeconds >= 0.40 && accumulatedArcRad < 0.12 && stalled;
      boolean timedOut = whipElapsedSeconds >= cfg.maxWhipDurationSeconds || wedged;
      if (arcReached || timedOut) {
        // Stay alive while RB remains held so the driver can flick and dodge again immediately!
        phase = (flickReleased || turnFrac <= rearmFrac) ? Phase.ARMED : Phase.WAIT_NEUTRAL;
        return new DodgeStep(out, Translation2d.ZERO, 0.0, Archetype.NONE, false);
      }

      double rumbleLevel = whipElapsedSeconds < 0.09 ? 0.85 : 0.35;
      ChassisVelocities cmdRobot =
          new ChassisVelocities(
                  dashDirField.getX() * dashSpeedMps,
                  dashDirField.getY() * dashSpeedMps,
                  spinSign * cfg.whipOmegaRadPerSec)
              .toRobotRelative(heading);
      return new DodgeStep(
          cmdRobot, latchedFulcrumRobot, rumbleLevel, Archetype.MATADOR_CUT, false);
    }

    private void startWhip(
        ChassisVelocities desiredRobot, ChassisState state, Rotation2d heading, double turnFrac) {
      phase = Phase.WHIP;
      flickReleased = false;
      triggerOmegaSign = Math.signum(desiredRobot.omega);
      // Flick Right Stick Left (+omega) -> jukeLeft = +1 (dodge Left, CW around front-left).
      // Flick Right Stick Right (-omega) -> jukeLeft = -1 (dodge Right, CCW around front-right).
      spinSign = -triggerOmegaSign;
      peakTurnFrac = turnFrac;
      accumulatedArcRad = 0.0;
      whipElapsedSeconds = 0.0;
      lastHeading = heading;
      latchMatadorGeometry(desiredRobot, state, heading);
      updateTargetArcFromPeakTurn();
    }

    private void updateTargetArcFromPeakTurn() {
      double trig = Math.clamp(cfg.triggerTurnFraction, 0.02, 0.85);
      double normMag = Math.clamp((peakTurnFrac - trig) / Math.max(0.05, 0.92 - trig), 0.0, 1.0);
      double minArc = Math.min(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      double maxArc = Math.max(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      targetArcRad = minArc + normMag * (maxArc - minArc);
    }

    private void latchMatadorGeometry(
        ChassisVelocities desiredRobot, ChassisState state, Rotation2d heading) {
      ChassisVelocities measField = state.measuredSpeeds().toFieldRelative(heading);
      double measSpd = Math.hypot(measField.vx, measField.vy);
      ChassisVelocities stickField = desiredRobot.toFieldRelative(heading);
      double stickSpd = Math.hypot(stickField.vx, stickField.vy);

      // Anchor dodge direction to the driver's active Left-Stick travel vector first so chained or
      // mid-dodge canceled flicks always dodge Left/Right relative to intended travel!
      double fx;
      double fy;
      if (stickSpd >= 0.25) {
        fx = stickField.vx / stickSpd;
        fy = stickField.vy / stickSpd;
      } else if (measSpd >= kApproachMotionThresholdMps) {
        fx = measField.vx / measSpd;
        fy = measField.vy / measSpd;
      } else {
        fx = heading.getCos();
        fy = heading.getSin();
      }
      double nx = -fy;
      double ny = fx;
      double forwardSpd = measField.vx * fx + measField.vy * fy;
      boolean moving = forwardSpd >= kApproachMotionThresholdMps;

      // Flick Left (+omega) -> jukeLeft = +1 (dodge Left); Flick Right (-omega) -> jukeLeft = -1.
      // Place fulcrum at 45 deg ahead-and-dodge-side in travel coordinates so every heading (even
      // arbitrary post-dodge angles like -115 deg or +37 deg) produces identical vault geometry!
      double jukeLeft = triggerOmegaSign;
      double fulcrumRadius = moduleRadiusMeters * cfg.vaultFulcrumScale;
      double invSqrt2 = 0.7071067811865475;
      Translation2d fulcrumField =
          new Translation2d(
              (fx + jukeLeft * nx) * invSqrt2 * fulcrumRadius,
              (fy + jukeLeft * ny) * invSqrt2 * fulcrumRadius);
      latchedFulcrumRobot =
          fulcrumField.rotateBy(new Rotation2d(heading.getCos(), -heading.getSin()));

      double cutAngle = Units.degreesToRadians(moving ? 100.0 : 65.0);
      dashDirField =
          new Translation2d(
              fx * Math.cos(cutAngle) + jukeLeft * nx * Math.sin(cutAngle),
              fy * Math.cos(cutAngle) + jukeLeft * ny * Math.sin(cutAngle));
      dashSpeedMps =
          maxModuleSpeedMps
              * (moving ? cfg.vaultGlideSpeedFraction : cfg.standstillGlideSpeedFraction);
    }
  }

  /**
   * Builds a Matador Cut dodge command (bind with {@code button.onTrue(...)}).
   *
   * @param chassis swerve chassis
   * @param holdButton supplier returning true while the dodge button remains held
   * @param rumbleOutput optional haptic feedback consumer in {@code [0, 1]} (nullable)
   * @param config dodge tuning parameters
   * @return self-completing Matador Cut command
   */
  public static Command createCommand(
      SwerveChassis chassis,
      BooleanSupplier holdButton,
      DoubleConsumer rumbleOutput,
      Config config) {
    Objects.requireNonNull(chassis, "chassis");
    Objects.requireNonNull(holdButton, "holdButton");
    Objects.requireNonNull(config, "config");

    TunableRegistry.remove("/Swerve/Chassis/Dodge");
    Tunables.publish("/Swerve/Chassis/Dodge", config);
    return new DodgeCommand(
        chassis, holdButton, rumbleOutput != null ? rumbleOutput : v -> {}, config);
  }

  private static final class DodgeCommand extends Command {
    private final SwerveChassis chassis;
    private final BooleanSupplier holdButton;
    private final DoubleConsumer rumble;
    private final Engine engine;
    private boolean wasHeld = false;

    DodgeCommand(
        SwerveChassis chassis, BooleanSupplier holdButton, DoubleConsumer rumble, Config cfg) {
      this.chassis = chassis;
      this.holdButton = holdButton;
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
      chassis.addSpeedModifier((desired, state) -> {
        DodgeStep s = engine.step(desired, state, holdButton.getAsBoolean());
        desired.vx = s.fulcrumSpeedsRobot().vx;
        desired.vy = s.fulcrumSpeedsRobot().vy;
        desired.omega = s.fulcrumSpeedsRobot().omega;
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
