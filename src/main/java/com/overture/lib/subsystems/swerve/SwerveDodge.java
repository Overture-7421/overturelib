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
 * Matador Cut corner-pivot swerve dodge triggered by holding the dodge button ({@code RB}),
 * centering the drive stick to {@code 0}, and flicking in the desired dodge direction.
 *
 * <ul>
 *   <li><b>Arm ({@code RB} held):</b> Normal driving continues untouched until the drive stick
 *       visits neutral ({@code 0}) and flicks outward.
 *   <li><b>Flick Magnitude -&gt; Arc Sweep:</b> Peak flick magnitude scales the corner-pivot swing
 *       from {@link Config#minCutAngleRad} ({@code 55 deg} quick side-step) up to {@link
 *       Config#maxCutAngleRad} ({@code 135 deg} full wrap around a defender).
 *   <li><b>Hold Ownership:</b> Releasing {@code RB} ends the dodge immediately; once a completed
 *       arc finishes, {@code RB} must be released and pressed again to arm the next dodge.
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
    /** Corner-pivot swing angle for a light flick just above the trigger threshold (radians). */
    public double minCutAngleRad = Units.degreesToRadians(55.0);

    /** Corner-pivot swing angle for a full-magnitude stick flick (radians). */
    public double maxCutAngleRad = Units.degreesToRadians(135.0);

    /** Peak angular whip rate requested around the corner fulcrum (rad/s). */
    public double whipOmegaRadPerSec = 8.6;

    /** Fulcrum radius scale relative to module location during Matador corner cuts. */
    public double vaultFulcrumScale = 0.80;

    /** Fraction of max module speed used to glide the fulcrum laterally when moving. */
    public double vaultGlideSpeedFraction = 0.52;

    /** Fraction of max module speed used to glide along the flick direction from standstill. */
    public double standstillGlideSpeedFraction = 0.72;

    /** Normalized stick speed below which the stick counts as centered at {@code 0}. */
    public double neutralDeadbandFraction = 0.12;

    /** Normalized stick speed above which a post-zero flick starts the Matador Cut. */
    public double triggerStickFraction = 0.16;

    /**
     * Window after flick start during which rising stick travel updates peak flick magnitude (s).
     */
    public double flickCaptureWindowSeconds = 0.09;

    /** Safety timeout for the active whip phase if wedged against an obstacle (seconds). */
    public double maxWhipDurationSeconds = 0.85;

    /** Standard FRC field width used for dead-straight tie-breaking (meters). */
    public double fieldWidthMeters = 8.07;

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
          "TriggerStickFraction",
          () -> triggerStickFraction,
          v -> {
            if (Double.isFinite(v)) triggerStickFraction = MathUtil.clamp(v, 0.08, 0.60);
          },
          cfg);
      table.publishDouble(
          "FlickCaptureWindowMs",
          () -> flickCaptureWindowSeconds * 1000.0,
          v -> {
            if (Double.isFinite(v))
              flickCaptureWindowSeconds = MathUtil.clamp(v, 20.0, 250.0) / 1000.0;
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
    private boolean neutralVisited = false;
    private boolean hadApproachMotion = false;
    private Translation2d approachDirField = new Translation2d(1.0, 0.0);
    private double peakFlickFrac = 0.0;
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

    /** Arms a new dodge cycle on {@code RB} press; waits for {@code 0 -> direction} stick flick. */
    public void start(Rotation2d currentHeading) {
      phase = Phase.ARMED;
      neutralVisited = false;
      hadApproachMotion = false;
      peakFlickFrac = 0.0;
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
      ChassisSpeeds liveDesField = ChassisSpeeds.fromRobotRelativeSpeeds(out, heading);
      Translation2d liveStickField =
          new Translation2d(liveDesField.vxMetersPerSecond, liveDesField.vyMetersPerSecond);
      double stickFrac = MathUtil.clamp(liveStickField.getNorm() / maxModuleSpeedMps, 0.0, 1.0);

      boolean justTriggered = false;
      if (phase == Phase.ARMED) {
        ChassisSpeeds measField =
            ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
        double measSpd = Math.hypot(measField.vxMetersPerSecond, measField.vyMetersPerSecond);
        if (measSpd >= kApproachMotionThresholdMps) {
          approachDirField =
              new Translation2d(
                  measField.vxMetersPerSecond / measSpd, measField.vyMetersPerSecond / measSpd);
          hadApproachMotion = true;
        }

        if (stickFrac <= cfg.neutralDeadbandFraction) {
          neutralVisited = true;
        }

        double effectiveTrigger =
            Math.max(cfg.neutralDeadbandFraction + 0.02, cfg.triggerStickFraction);
        if (neutralVisited && stickFrac >= effectiveTrigger && liveStickField.getNorm() > 1e-3) {
          phase = Phase.WHIP;
          peakFlickFrac = stickFrac;
          accumulatedArcRad = 0.0;
          whipElapsedSeconds = 0.0;
          lastHeading = heading;
          configureMatadorFromFlick(liveStickField, state.pose().getY(), heading);
          justTriggered = true;
        } else {
          // Still armed waiting for 0 -> flick: pass normal driving straight through untouched.
          return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, false);
        }
      }

      if (!justTriggered) {
        double dYaw = MathUtil.angleModulus(heading.minus(lastHeading).getRadians());
        accumulatedArcRad += Math.max(0.0, dYaw * spinSign);
        lastHeading = heading;
        whipElapsedSeconds += dt;

        // Capture peak outward flick magnitude over the initial ~90 ms thumb travel window.
        if (whipElapsedSeconds <= cfg.flickCaptureWindowSeconds
            && stickFrac > peakFlickFrac
            && liveStickField.getNorm() > 1e-3) {
          double prevSign = spinSign;
          peakFlickFrac = stickFrac;
          configureMatadorFromFlick(liveStickField, state.pose().getY(), heading);
          if (spinSign * prevSign < 0.0) {
            accumulatedArcRad = 0.0;
          }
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

    private void configureMatadorFromFlick(
        Translation2d flickField, double fieldY, Rotation2d heading) {
      double spd = flickField.getNorm();
      Translation2d u = flickField.div(spd);

      double effectiveTrigger =
          Math.max(cfg.neutralDeadbandFraction + 0.02, cfg.triggerStickFraction);
      double normMag =
          MathUtil.clamp(
              (peakFlickFrac - effectiveTrigger) / Math.max(0.05, 0.95 - effectiveTrigger),
              0.0,
              1.0);
      double minArc = Math.min(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      double maxArc = Math.max(cfg.minCutAngleRad, cfg.maxCutAngleRad);
      targetArcRad = minArc + normMag * (maxArc - minArc);

      if (hadApproachMotion) {
        double fx = approachDirField.getX();
        double fy = approachDirField.getY();
        double nx = -fy;
        double ny = fx;

        double cross = fx * u.getY() - fy * u.getX();
        double jukeLeft;
        if (Math.abs(cross) > 0.12) {
          jukeLeft = Math.signum(cross);
        } else {
          double toCenterY = (0.5 * cfg.fieldWidthMeters) - fieldY;
          double centerDotLeft = ny * toCenterY;
          jukeLeft = Math.abs(centerDotLeft) > 0.05 ? Math.signum(centerDotLeft) : 1.0;
        }
        spinSign = -jukeLeft;
        latchedFulcrumRobot =
            selectCornerModule(fx + 0.95 * jukeLeft * nx, fy + 0.95 * jukeLeft * ny, heading)
                .times(cfg.vaultFulcrumScale);
        double cutAngle = Units.degreesToRadians(100.0);
        dashDirField =
            new Translation2d(
                fx * Math.cos(cutAngle) + jukeLeft * nx * Math.sin(cutAngle),
                fy * Math.cos(cutAngle) + jukeLeft * ny * Math.sin(cutAngle));
        dashSpeedMps = maxModuleSpeedMps * cfg.vaultGlideSpeedFraction;
      } else {
        double hx = heading.getCos();
        double hy = heading.getSin();
        double noseCross = hx * u.getY() - hy * u.getX();
        double jukeLeft =
            Math.abs(noseCross) > 0.12
                ? Math.signum(noseCross)
                : (fieldY <= 0.5 * cfg.fieldWidthMeters ? 1.0 : -1.0);
        spinSign = -jukeLeft;
        latchedFulcrumRobot =
            selectCornerModule(u.getX(), u.getY(), heading).times(cfg.vaultFulcrumScale * 0.70);
        dashDirField = u;
        dashSpeedMps = maxModuleSpeedMps * cfg.standstillGlideSpeedFraction;
      }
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
