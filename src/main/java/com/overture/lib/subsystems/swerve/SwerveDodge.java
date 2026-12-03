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

/**
 * Matador Cut corner-pivot swerve dodge controlled by {@code RB} + Right Stick (rotation axis),
 * keeping Left Stick translation completely uninterrupted:
 *
 * <ul>
 *   <li><b>Hold {@code RB} while driving:</b> Normal Left-Stick driving passes straight through
 *       untouched until the Right Stick commands rotation ({@code >= 10%}), or triggers immediately
 *       if the Right Stick is already pushed when {@code RB} is pressed.
 *   <li><b>Right Stick Spin -&gt; Arc Direction &amp; Sweep:</b> Spin direction matches normal
 *       turning (Right Stick Left = CCW spin around front-right corner; Right Stick Right = CW spin
 *       around front-left corner), while peak Right Stick deflection scales the swing from {@link
 *       Config#minCutAngleRad} ({@code 55 deg} quick side-step) up to {@link Config#maxCutAngleRad}
 *       ({@code 135 deg} full wrap around a defender).
 *   <li><b>Hold Ownership:</b> Releasing {@code RB} ends the dodge immediately; once an arc
 *       completes, {@code RB} must be released and pressed again to arm the next dodge.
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
    public double maxWhipDurationSeconds = 0.85;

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
              minCutAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 25.0, 110.0));
          },
          cfg);
      table.publishDouble(
          "MaxCutDegrees",
          () -> Units.radiansToDegrees(maxCutAngleRad),
          v -> {
            if (Double.isFinite(v))
              maxCutAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 75.0, 180.0));
          },
          cfg);
      table.publishDouble(
          "WhipOmegaRadPerSec",
          () -> whipOmegaRadPerSec,
          v -> {
            if (Double.isFinite(v)) whipOmegaRadPerSec = MathUtil.clamp(v, 3.0, 12.0);
          },
          cfg);
      table.publishDouble(
          "VaultFulcrumScale",
          () -> vaultFulcrumScale,
          v -> {
            if (Double.isFinite(v)) vaultFulcrumScale = MathUtil.clamp(v, 0.3, 1.5);
          },
          cfg);
      table.publishDouble(
          "VaultGlideSpeedFraction",
          () -> vaultGlideSpeedFraction,
          v -> {
            if (Double.isFinite(v)) vaultGlideSpeedFraction = MathUtil.clamp(v, 0.2, 1.0);
          },
          cfg);
      table.publishDouble(
          "TriggerTurnFraction",
          () -> triggerTurnFraction,
          v -> {
            if (Double.isFinite(v)) triggerTurnFraction = MathUtil.clamp(v, 0.04, 0.50);
          },
          cfg);
    }
  }

  private enum Phase {
    ARMED,
    WHIP,
    DONE
  }

  private SwerveDodge() {}

  /**
   * Output of one dodge evaluation step.
   *
   * @param fulcrumSpeedsRobot desired robot-relative speeds (at COR if non-zero, else center)
   * @param centerOfRotationRobot active robot-frame fulcrum offset in meters
   * @param rumbleIntensity controller rumble feedback in {@code [0, 1]}
   * @param archetype active move archetype ({@link Archetype#MATADOR_CUT} while arcing)
   * @param finished true once the dodge has ended (via arc completion or button release)
   */
  public record DodgeStep(
      ChassisSpeeds fulcrumSpeedsRobot,
      Translation2d centerOfRotationRobot,
      double rumbleIntensity,
      Archetype archetype,
      boolean finished) {}

  /** Hardware-free state machine driving {@link SwerveDodge}. */
  public static final class Engine {
    private static final double kApproachMotionThresholdMps = 0.55;

    private final Translation2d[] moduleLocations;
    private final double maxModuleSpeedMps;
    private final Config cfg;

    private Phase phase = Phase.DONE;
    private double peakTurnFrac = 0.0;
    private double targetArcRad = 0.0;
    private double spinSign = -1.0;
    private Translation2d latchedFulcrumRobot = Translation2d.kZero;
    private Translation2d dashDirField = Translation2d.kZero;
    private double dashSpeedMps = 0.0;
    private double accumulatedArcRad = 0.0;
    private Rotation2d lastHeading = Rotation2d.kZero;
    private double whipElapsedSeconds = 0.0;

    public Engine(Translation2d[] moduleLocations, double maxModuleSpeedMps, Config config) {
      this.moduleLocations = Objects.requireNonNull(moduleLocations, "moduleLocations").clone();
      this.maxModuleSpeedMps = Math.max(0.5, maxModuleSpeedMps);
      this.cfg = Objects.requireNonNull(config, "config");
    }

    /**
     * Arms a new dodge cycle on {@code RB} press; triggers as soon as Right Stick commands turn.
     */
    public void start(Rotation2d currentHeading) {
      phase = Phase.ARMED;
      peakTurnFrac = 0.0;
      targetArcRad = 0.0;
      accumulatedArcRad = 0.0;
      whipElapsedSeconds = 0.0;
      lastHeading = Objects.requireNonNull(currentHeading, "currentHeading");
    }

    public void cancel() {
      phase = Phase.DONE;
    }

    public boolean isFinished() {
      return phase == Phase.DONE;
    }

    public Archetype getArchetype() {
      return phase == Phase.WHIP ? Archetype.MATADOR_CUT : Archetype.NONE;
    }

    public DodgeStep step(
        ChassisSpeeds driverDesiredRobot, ChassisState state, boolean buttonHeld) {
      ChassisSpeeds out =
          new ChassisSpeeds(
              driverDesiredRobot.vxMetersPerSecond,
              driverDesiredRobot.vyMetersPerSecond,
              driverDesiredRobot.omegaRadiansPerSecond);

      if (!buttonHeld || phase == Phase.DONE) {
        phase = Phase.DONE;
        return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, true);
      }

      Rotation2d heading = state.pose().getRotation();
      double dt = state.dtSeconds();
      double maxOmega = Math.max(1.0, cfg.maxDriverOmegaRadPerSec);
      double turnFrac = MathUtil.clamp(Math.abs(out.omegaRadiansPerSecond) / maxOmega, 0.0, 1.0);

      boolean justTriggered = false;
      if (phase == Phase.ARMED) {
        if (turnFrac >= cfg.triggerTurnFraction && Math.abs(out.omegaRadiansPerSecond) > 1e-3) {
          phase = Phase.WHIP;
          spinSign = Math.signum(out.omegaRadiansPerSecond);
          peakTurnFrac = turnFrac;
          accumulatedArcRad = 0.0;
          whipElapsedSeconds = 0.0;
          lastHeading = heading;
          latchMatadorGeometry(out, state, heading);
          updateTargetArcFromPeakTurn();
          justTriggered = true;
        } else {
          // Right Stick is centered: pass Left-Stick driving straight through untouched!
          return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, false);
        }
      }

      if (!justTriggered) {
        double dYaw = MathUtil.angleModulus(heading.minus(lastHeading).getRadians());
        accumulatedArcRad += Math.max(0.0, dYaw * spinSign);
        lastHeading = heading;
        whipElapsedSeconds += dt;

        // Allow pushing the Right Stick further in the same spin direction to expand target arc.
        if (out.omegaRadiansPerSecond * spinSign > 0.0 && turnFrac > peakTurnFrac) {
          peakTurnFrac = turnFrac;
          updateTargetArcFromPeakTurn();
        }
      } else {
        whipElapsedSeconds += dt;
      }

      boolean arcReached = accumulatedArcRad >= targetArcRad && whipElapsedSeconds >= 0.12;
      boolean wedged = whipElapsedSeconds >= 0.30 && accumulatedArcRad < 0.12;
      boolean timedOut = whipElapsedSeconds >= cfg.maxWhipDurationSeconds || wedged;
      if (arcReached || timedOut) {
        phase = Phase.DONE;
        return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, true);
      }

      double rumbleLevel = whipElapsedSeconds < 0.09 ? 0.85 : 0.35;
      ChassisSpeeds cmdRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(
              new ChassisSpeeds(
                  dashDirField.getX() * dashSpeedMps,
                  dashDirField.getY() * dashSpeedMps,
                  spinSign * cfg.whipOmegaRadPerSec),
              heading);
      return new DodgeStep(
          cmdRobot, latchedFulcrumRobot, rumbleLevel, Archetype.MATADOR_CUT, false);
    }

    private void updateTargetArcFromPeakTurn() {
      double trig = MathUtil.clamp(cfg.triggerTurnFraction, 0.02, 0.85);
      double normMag =
          MathUtil.clamp((peakTurnFrac - trig) / Math.max(0.05, 0.92 - trig), 0.0, 1.0);
      double minArc = Math.min(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      double maxArc = Math.max(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      targetArcRad = minArc + normMag * (maxArc - minArc);
    }

    private void latchMatadorGeometry(
        ChassisSpeeds desiredRobot, ChassisState state, Rotation2d heading) {
      ChassisSpeeds measField =
          ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
      double measSpd = Math.hypot(measField.vxMetersPerSecond, measField.vyMetersPerSecond);
      ChassisSpeeds stickField = ChassisSpeeds.fromRobotRelativeSpeeds(desiredRobot, heading);
      double stickSpd = Math.hypot(stickField.vxMetersPerSecond, stickField.vyMetersPerSecond);

      boolean moving = measSpd >= kApproachMotionThresholdMps;
      double fx;
      double fy;
      if (moving) {
        fx = measField.vxMetersPerSecond / measSpd;
        fy = measField.vyMetersPerSecond / measSpd;
      } else if (stickSpd >= 0.25) {
        fx = stickField.vxMetersPerSecond / stickSpd;
        fy = stickField.vyMetersPerSecond / stickSpd;
      } else {
        fx = heading.getCos();
        fy = heading.getSin();
      }
      double nx = -fy;
      double ny = fx;

      // Spin matches normal Right Stick turning (+omega = CCW around front-right corner, swinging
      // body right; -omega = CW around front-left corner, swinging body left).
      double jukeLeft = -spinSign;
      latchedFulcrumRobot =
          selectCornerModule(fx + 0.95 * jukeLeft * nx, fy + 0.95 * jukeLeft * ny, heading)
              .times(cfg.vaultFulcrumScale);

      double cutAngle = Units.degreesToRadians(moving ? 100.0 : 65.0);
      dashDirField =
          new Translation2d(
              fx * Math.cos(cutAngle) + jukeLeft * nx * Math.sin(cutAngle),
              fy * Math.cos(cutAngle) + jukeLeft * ny * Math.sin(cutAngle));
      dashSpeedMps =
          maxModuleSpeedMps
              * (moving ? cfg.vaultGlideSpeedFraction : cfg.standstillGlideSpeedFraction);
    }

    private Translation2d selectCornerModule(
        double queryFieldX, double queryFieldY, Rotation2d heading) {
      Translation2d queryRobot =
          new Translation2d(queryFieldX, queryFieldY)
              .rotateBy(new Rotation2d(heading.getCos(), -heading.getSin()));
      Translation2d best = moduleLocations[0];
      double bestScore = Double.NEGATIVE_INFINITY;
      for (Translation2d loc : moduleLocations) {
        double score = loc.getX() * queryRobot.getX() + loc.getY() * queryRobot.getY();
        if (score > bestScore) {
          bestScore = score;
          best = loc;
        }
      }
      return best;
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
      chassis.addSpeedModifier(
          (desired, state) -> {
            DodgeStep s = engine.step(desired, state, holdButton.getAsBoolean());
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
