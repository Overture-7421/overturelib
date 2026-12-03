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
 * Videogame-style directional swerve dodge with {@code [-120 ms, +60 ms]} stick-flick capture and
 * three physically distinct move archetypes:
 *
 * <ul>
 *   <li><b>{@link Archetype#WAVE_DASH} (Shallow Forward-Diagonal Flick, {@code 8-55 deg}):</b>
 *       High-speed diagonal lane-slash + crisp {@code 35-50 deg} nose-snap that preserves full
 *       downfield sprint momentum.
 *   <li><b>{@link Archetype#MATADOR_CUT} (Sideways / Wide Flick {@code >=55 deg}, or Straight-Ahead
 *       Sideline Assist):</b> Plants the leading escape corner, checks forward lunge, and whips
 *       purely sideways ({@code ~1 m}) around a point-blank blocker.
 *   <li><b>{@link Archetype#CONTACT_PARRY} (Collision or Pinned {@code <45%} Speed):</b> Plants out
 *       at the bumper corner ({@code 1.15x}) for a {@code 155 deg} lever roll-off with max haptic
 *       rumble.
 * </ul>
 */
public final class SwerveDodge {
  /** Distinct physical dodge archetypes selected by stick flick angle or contact state. */
  public enum Archetype {
    NONE,
    WAVE_DASH,
    MATADOR_CUT,
    CONTACT_PARRY
  }

  /**
   * Zero-allocation rolling {@code 400 ms} (20-tick) buffer of field-frame stick commands and
   * measured chassis velocities so flicks executed up to {@code 260 ms} <i>before</i> pressing
   * dodge are captured against the true pre-flick travel vector, while distinguishing genuine
   * defender/wall pins from normal launch inertia.
   */
  public static final class InputHistory {
    private static final int kCapacity = 20;
    private static final double kMovingSpeedThresholdMps = 0.65;
    private final double[] stickVx = new double[kCapacity];
    private final double[] stickVy = new double[kCapacity];
    private final double[] measVx = new double[kCapacity];
    private final double[] measVy = new double[kCapacity];
    private int head = 0;
    private int count = 0;
    private int pinnedTicks = 0;

    public void record(
        double fieldStickVx, double fieldStickVy, double fieldMeasVx, double fieldMeasVy) {
      double stickSpd = Math.hypot(fieldStickVx, fieldStickVy);
      if (stickSpd > 1.40 && count > 0) {
        int prevIdx = (head - 1 + kCapacity) % kCapacity;
        double prevStickVx = stickVx[prevIdx];
        double prevStickVy = stickVy[prevIdx];
        double prevStickSpd = Math.hypot(prevStickVx, prevStickVy);
        double stickAlign =
            prevStickSpd > 0.50
                ? (fieldStickVx * prevStickVx + fieldStickVy * prevStickVy)
                    / (stickSpd * prevStickSpd)
                : 0.0;
        double alongVelNow = (fieldMeasVx * fieldStickVx + fieldMeasVy * fieldStickVy) / stickSpd;
        double alongVelPrev =
            (measVx[prevIdx] * fieldStickVx + measVy[prevIdx] * fieldStickVy) / stickSpd;
        double alongAccelMps2 = (alongVelNow - alongVelPrev) / 0.02;

        if (stickAlign < 0.50) {
          // Stick direction reversed or jumped sharply: reset stall counter so reversals never
          // false-trigger Contact Parry.
          pinnedTicks = 0;
        } else if (alongVelNow < 0.42 * stickSpd && alongAccelMps2 < 1.8) {
          pinnedTicks = Math.min(25, pinnedTicks + 1);
        } else {
          pinnedTicks = Math.max(0, pinnedTicks - 2);
        }
      } else {
        pinnedTicks = Math.max(0, pinnedTicks - 2);
      }

      stickVx[head] = fieldStickVx;
      stickVy[head] = fieldStickVy;
      measVx[head] = fieldMeasVx;
      measVy[head] = fieldMeasVy;
      head = (head + 1) % kCapacity;
      if (count < kCapacity) {
        count++;
      }
    }

    /**
     * Returns true when the driver has commanded {@code > 1.4 m/s} for at least {@code ~200 ms}
     * while the chassis remains blocked ({@code < 42%} of stick speed and not accelerating).
     */
    public boolean isPinned() {
      return pinnedTicks >= 10;
    }

    /**
     * Returns the pre-flick measured field velocity from up to {@code maxLookbackTicks} (~260 ms)
     * ago, preferring the earliest moving sample ({@code >= 0.65 m/s}) so dodging shortly after
     * launching from rest still sees the true travel heading.
     */
    public Translation2d preFlickMeasuredVelocity(Translation2d fallback, int maxLookbackTicks) {
      if (count == 0) {
        return fallback;
      }
      int maxK = Math.min(count, Math.max(1, maxLookbackTicks));
      for (int k = maxK; k >= 1; k--) {
        int idx = (head - k + kCapacity) % kCapacity;
        double vx = measVx[idx];
        double vy = measVy[idx];
        if (Math.hypot(vx, vy) >= kMovingSpeedThresholdMps) {
          return new Translation2d(vx, vy);
        }
      }
      int oldestIdx = (head - maxK + kCapacity) % kCapacity;
      return new Translation2d(measVx[oldestIdx], measVy[oldestIdx]);
    }

    /**
     * Scans the last {@code maxLookbackTicks} (~260 ms) of stick inputs and returns the sample with
     * the largest angular deflection from {@code refDir} (accepting light flicks {@code >= 0.22
     * m/s}).
     */
    public Translation2d findPeakFlickStick(
        Translation2d refDir, Translation2d liveStick, int maxLookbackTicks) {
      Translation2d best = liveStick;
      double bestScore = flickScore(refDir, liveStick);
      int n = Math.min(count, Math.max(0, maxLookbackTicks));
      for (int k = 1; k <= n; k++) {
        int idx = (head - k + kCapacity) % kCapacity;
        Translation2d candidate = new Translation2d(stickVx[idx], stickVy[idx]);
        double score = flickScore(refDir, candidate);
        if (score > bestScore) {
          bestScore = score;
          best = candidate;
        }
      }
      return best;
    }

    /**
     * Scans the last {@code maxLookbackTicks} for the strongest stick vector by magnitude (used for
     * standstill / slow-roll directional bursts).
     */
    public Translation2d findStrongestStick(Translation2d liveStick, int maxLookbackTicks) {
      Translation2d best = liveStick;
      double bestNorm = liveStick.getNorm();
      int n = Math.min(count, Math.max(0, maxLookbackTicks));
      for (int k = 1; k <= n; k++) {
        int idx = (head - k + kCapacity) % kCapacity;
        Translation2d candidate = new Translation2d(stickVx[idx], stickVy[idx]);
        double norm = candidate.getNorm();
        if (norm > bestNorm) {
          bestNorm = norm;
          best = candidate;
        }
      }
      return best;
    }

    private static double flickScore(Translation2d refDir, Translation2d stick) {
      double spd = stick.getNorm();
      if (spd < 0.22) {
        return -1.0;
      }
      double dot = (refDir.getX() * stick.getX() + refDir.getY() * stick.getY()) / spd;
      double angleRad = Math.acos(MathUtil.clamp(dot, -1.0, 1.0));
      return angleRad * Math.min(1.0, spd / 0.90);
    }
  }

  /** Live-tunable parameters for {@link SwerveDodge}. */
  public static final class Config implements ComplexTunable {
    /** Minimum whip angle committed on a quick button tap in Matador mode (radians). */
    public double quickCutAngleRad = Units.degreesToRadians(68.0);

    /** Snap-spin angle for Forward-Diagonal Wave-Dash (radians). */
    public double waveDashAngleRad = Units.degreesToRadians(50.0);

    /** Full whip angle when holding dodge in Sideways Matador mode (radians). */
    public double vaultMaxAngleRad = Units.degreesToRadians(125.0);

    /** Full roll-off angle when holding dodge during a Contact Parry (radians). */
    public double parryMaxAngleRad = Units.degreesToRadians(155.0);

    /** Peak angular whip rate requested during the dodge (rad/s). */
    public double whipOmegaRadPerSec = 8.6;

    /** Fulcrum radius scale relative to module location during Matador corner cuts. */
    public double vaultFulcrumScale = 0.80;

    /** Fulcrum radius scale relative to module location during Contact Parry roll-offs. */
    public double parryFulcrumScale = 1.15;

    /** Fraction of max module speed used during Sideways Matador cuts. */
    public double vaultGlideSpeedFraction = 0.50;

    /** Fraction of max module speed used during Forward-Diagonal Wave-Dash slashes. */
    public double waveDashSpeedFraction = 0.94;

    /** Fraction of max module speed used when burst-dodging from standstill or slow roll. */
    public double standstillBurstSpeedFraction = 0.90;

    /** Fraction of max module speed used to advance the fulcrum during Contact Parry. */
    public double parryGlideSpeedFraction = 0.14;

    /** Post-input leniency window allowing stick flicks arriving right AFTER RB press (seconds). */
    public double flickWindowAfterPressSeconds = 0.14;

    /**
     * Duration of committed dash exit carry so quick flick+taps keep their silhouette (seconds).
     */
    public double exitBlendSeconds = 0.14;

    /** Hard safety timeout for the active whip phase if wedged against walls (seconds). */
    public double maxWhipDurationSeconds = 0.85;

    /** Standard FRC field width used for sideline-avoidance tie-breaking (meters). */
    public double fieldWidthMeters = 8.07;

    @Override
    public String getTunableType() {
      return "SwerveDodge";
    }

    @Override
    public void publishTunable(TunableTable table) {
      TunableConfig cfg = TunableConfig.of(TunableOption.GET_ON_CHANGE);
      table.publishDouble(
          "QuickCutDegrees",
          () -> Units.radiansToDegrees(quickCutAngleRad),
          v -> {
            if (Double.isFinite(v))
              quickCutAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 30.0, 120.0));
          },
          cfg);
      table.publishDouble(
          "WaveDashDegrees",
          () -> Units.radiansToDegrees(waveDashAngleRad),
          v -> {
            if (Double.isFinite(v))
              waveDashAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 45.0, 140.0));
          },
          cfg);
      table.publishDouble(
          "VaultMaxDegrees",
          () -> Units.radiansToDegrees(vaultMaxAngleRad),
          v -> {
            if (Double.isFinite(v))
              vaultMaxAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 75.0, 180.0));
          },
          cfg);
      table.publishDouble(
          "ParryMaxDegrees",
          () -> Units.radiansToDegrees(parryMaxAngleRad),
          v -> {
            if (Double.isFinite(v))
              parryMaxAngleRad = Units.degreesToRadians(MathUtil.clamp(v, 90.0, 195.0));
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
          "WaveDashSpeedFraction",
          () -> waveDashSpeedFraction,
          v -> {
            if (Double.isFinite(v)) waveDashSpeedFraction = MathUtil.clamp(v, 0.4, 1.0);
          },
          cfg);
      table.publishDouble(
          "StandstillBurstSpeedFraction",
          () -> standstillBurstSpeedFraction,
          v -> {
            if (Double.isFinite(v)) standstillBurstSpeedFraction = MathUtil.clamp(v, 0.4, 1.0);
          },
          cfg);
      table.publishDouble(
          "FlickWindowAfterPressMs",
          () -> flickWindowAfterPressSeconds * 1000.0,
          v -> {
            if (Double.isFinite(v))
              flickWindowAfterPressSeconds = MathUtil.clamp(v, 20.0, 300.0) / 1000.0;
          },
          cfg);
    }
  }

  private enum Phase {
    INIT,
    WHIP,
    EXIT_BLEND,
    DONE
  }

  private SwerveDodge() {}

  /**
   * Output of one dodge evaluation step.
   *
   * @param fulcrumSpeedsRobot desired robot-relative speeds (at COR if non-zero, else center)
   * @param centerOfRotationRobot active robot-frame fulcrum offset in meters
   * @param rumbleIntensity controller rumble feedback in {@code [0, 1]}
   * @param archetype active move archetype
   * @param finished true once the dodge and exit blend have completed
   */
  public record DodgeStep(
      ChassisSpeeds fulcrumSpeedsRobot,
      Translation2d centerOfRotationRobot,
      double rumbleIntensity,
      Archetype archetype,
      boolean finished) {}

  /** Hardware-free state machine driving {@link SwerveDodge}. */
  public static final class Engine {
    private static final double kWaveDashMaxAngleRad = Units.degreesToRadians(55.0);
    private static final double kMovingSpeedThresholdMps = 0.65;
    private static final int kPreFlickLookbackTicks = 13;

    private final Translation2d[] moduleLocations;
    private final double maxModuleSpeedMps;
    private final Config cfg;
    private final InputHistory history;

    private Phase phase = Phase.DONE;
    private Archetype archetype = Archetype.NONE;
    private boolean lowSpeedBurst = false;
    private double spinSign = -1.0;
    private double jukeLeft = 1.0;
    private Translation2d refTravelDirField = new Translation2d(1.0, 0.0);
    private double peakFlickScore = -1.0;
    private double peakLowSpeedStickNorm = 0.0;
    private Translation2d latchedFulcrumRobot = Translation2d.kZero;
    private Translation2d dashDirField = Translation2d.kZero;
    private double dashSpeedMps = 0.0;
    private double minArcRad = 0.0;
    private double maxArcRad = 0.0;
    private double accumulatedArcRad = 0.0;
    private Rotation2d lastHeading = Rotation2d.kZero;
    private double whipElapsedSeconds = 0.0;
    private double exitElapsedSeconds = 0.0;
    private boolean prevButtonHeld = false;
    private boolean bufferedRetrigger = false;

    public Engine(Translation2d[] moduleLocations, double maxModuleSpeedMps, Config config) {
      this(moduleLocations, maxModuleSpeedMps, config, null);
    }

    public Engine(
        Translation2d[] moduleLocations,
        double maxModuleSpeedMps,
        Config config,
        InputHistory history) {
      this.moduleLocations = Objects.requireNonNull(moduleLocations, "moduleLocations").clone();
      this.maxModuleSpeedMps = Math.max(0.5, maxModuleSpeedMps);
      this.cfg = Objects.requireNonNull(config, "config");
      this.history = history;
    }

    public void start(Rotation2d currentHeading) {
      phase = Phase.INIT;
      archetype = Archetype.NONE;
      lowSpeedBurst = false;
      peakFlickScore = -1.0;
      peakLowSpeedStickNorm = 0.0;
      accumulatedArcRad = 0.0;
      whipElapsedSeconds = 0.0;
      exitElapsedSeconds = 0.0;
      prevButtonHeld = true;
      bufferedRetrigger = false;
      lastHeading = Objects.requireNonNull(currentHeading, "currentHeading");
    }

    /**
     * Notifies the engine of a fresh dodge-button rising edge so rapid double-taps and presses
     * during {@code EXIT_BLEND} chain immediately without being dropped by {@code
     * CommandScheduler}.
     */
    public void notifyButtonPressed(Rotation2d currentHeading) {
      if (phase == Phase.DONE
          || phase == Phase.EXIT_BLEND
          || (phase == Phase.WHIP && whipElapsedSeconds >= 0.18)) {
        start(currentHeading);
      } else if (phase == Phase.WHIP && whipElapsedSeconds >= 0.06) {
        bufferedRetrigger = true;
      }
      prevButtonHeld = true;
    }

    public void cancel() {
      phase = Phase.DONE;
      archetype = Archetype.NONE;
      bufferedRetrigger = false;
      prevButtonHeld = false;
    }

    public boolean isFinished() {
      return phase == Phase.DONE;
    }

    public boolean isContactParry() {
      return archetype == Archetype.CONTACT_PARRY;
    }

    public Archetype getArchetype() {
      return archetype;
    }

    public DodgeStep step(
        ChassisSpeeds driverDesiredRobot,
        ChassisState state,
        boolean colliding,
        boolean buttonHeld) {
      ChassisSpeeds out =
          new ChassisSpeeds(
              driverDesiredRobot.vxMetersPerSecond,
              driverDesiredRobot.vyMetersPerSecond,
              driverDesiredRobot.omegaRadiansPerSecond);
      Rotation2d heading = state.pose().getRotation();

      // Catch button rising edges directly inside step() as well so callers stepping Engine
      // directly get identical zero-drop chain/buffer behavior.
      boolean risingEdge = buttonHeld && !prevButtonHeld;
      prevButtonHeld = buttonHeld;
      if (risingEdge && phase != Phase.INIT) {
        if (phase == Phase.DONE
            || phase == Phase.EXIT_BLEND
            || (phase == Phase.WHIP && whipElapsedSeconds >= 0.18)) {
          start(heading);
        } else if (phase == Phase.WHIP && whipElapsedSeconds >= 0.06) {
          bufferedRetrigger = true;
        }
      }

      if (phase == Phase.DONE) {
        return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, true);
      }

      double dt = state.dtSeconds();
      ChassisSpeeds liveDesField = ChassisSpeeds.fromRobotRelativeSpeeds(out, heading);
      Translation2d liveStickVec =
          new Translation2d(liveDesField.vxMetersPerSecond, liveDesField.vyMetersPerSecond);

      if (phase == Phase.INIT) {
        initializeReferenceAndLatch(out, state, heading, colliding, liveStickVec);
        phase = Phase.WHIP;
      } else {
        double dYaw = MathUtil.angleModulus(heading.minus(lastHeading).getRadians());
        accumulatedArcRad += Math.max(0.0, dYaw * spinSign);
        lastHeading = heading;

        // Post-press flick leniency window (~140 ms): if the driver pressed RB slightly BEFORE
        // their thumb finished sweeping to the stick gate, upgrade direction & archetype live!
        if (phase == Phase.WHIP
            && archetype != Archetype.CONTACT_PARRY
            && whipElapsedSeconds <= cfg.flickWindowAfterPressSeconds) {
          double prevSign = spinSign;
          if (lowSpeedBurst) {
            double liveNorm = liveStickVec.getNorm();
            if (liveNorm >= 0.25 && liveNorm > peakLowSpeedStickNorm + 0.12) {
              peakLowSpeedStickNorm = liveNorm;
              configureLowSpeedBurst(
                  liveStickVec, out.omegaRadiansPerSecond, state.pose().getY(), heading);
              if (spinSign * prevSign < 0.0) {
                accumulatedArcRad = 0.0;
              }
            }
          } else {
            double liveScore = InputHistory.flickScore(refTravelDirField, liveStickVec);
            if (liveScore > peakFlickScore + 0.04) {
              peakFlickScore = liveScore;
              configureMovingDodge(
                  liveStickVec, out.omegaRadiansPerSecond, state.pose().getY(), heading);
              if (spinSign * prevSign < 0.0) {
                accumulatedArcRad = 0.0;
              }
            }
          }
        }
      }

      if (phase == Phase.WHIP) {
        whipElapsedSeconds += dt;
        double minDuration =
            lowSpeedBurst ? 0.28 : (archetype == Archetype.WAVE_DASH ? 0.38 : 0.16);
        boolean minCutReached = accumulatedArcRad >= minArcRad && whipElapsedSeconds >= minDuration;
        boolean fullArcReached =
            accumulatedArcRad >= maxArcRad && whipElapsedSeconds >= minDuration;
        boolean wedgedRotationally = whipElapsedSeconds >= 0.26 && accumulatedArcRad < 0.14;
        boolean timedOut = whipElapsedSeconds >= cfg.maxWhipDurationSeconds || wedgedRotationally;

        // Slingshot Cancel: once past initial 120 ms commit, pulling the stick hard opposite the
        // dash direction (> 115 deg) with RB released immediately aborts into the new line.
        boolean slingshotCancel = false;
        double liveSpd = liveStickVec.getNorm();
        if (!buttonHeld
            && whipElapsedSeconds >= 0.12
            && liveSpd > 0.50 * maxModuleSpeedMps
            && dashDirField.getNorm() > 0.5) {
          double align =
              (liveStickVec.getX() * dashDirField.getX()
                      + liveStickVec.getY() * dashDirField.getY())
                  / liveSpd;
          slingshotCancel = align < -0.42;
        }

        if (minCutReached && bufferedRetrigger) {
          start(heading);
          prevButtonHeld = buttonHeld;
          initializeReferenceAndLatch(out, state, heading, colliding, liveStickVec);
          phase = Phase.WHIP;
        } else if (fullArcReached
            || timedOut
            || slingshotCancel
            || (minCutReached && !buttonHeld)) {
          phase = Phase.EXIT_BLEND;
          exitElapsedSeconds = 0.0;
        }

        if (phase == Phase.WHIP) {
          double rumbleLevel =
              whipElapsedSeconds < 0.10
                  ? (archetype == Archetype.CONTACT_PARRY ? 1.0 : 0.80)
                  : 0.35;
          double targetOmega =
              lowSpeedBurst
                  ? spinSign * 5.6
                  : (archetype == Archetype.WAVE_DASH
                      ? spinSign * 4.2
                      : spinSign * cfg.whipOmegaRadPerSec);
          ChassisSpeeds cmdRobot =
              ChassisSpeeds.fromFieldRelativeSpeeds(
                  new ChassisSpeeds(
                      dashDirField.getX() * dashSpeedMps,
                      dashDirField.getY() * dashSpeedMps,
                      targetOmega),
                  heading);
          Translation2d cor =
              (archetype == Archetype.WAVE_DASH || lowSpeedBurst)
                  ? Translation2d.kZero
                  : latchedFulcrumRobot;
          return new DodgeStep(cmdRobot, cor, rumbleLevel, archetype, false);
        }
      }

      if (phase == Phase.EXIT_BLEND) {
        exitElapsedSeconds += dt;
        double progress =
            cfg.exitBlendSeconds > 1e-4
                ? MathUtil.clamp(exitElapsedSeconds / cfg.exitBlendSeconds, 0.0, 1.0)
                : 1.0;
        double keepDash = 1.0 - progress;
        Translation2d blendedFulcrum =
            (archetype == Archetype.WAVE_DASH || lowSpeedBurst)
                ? Translation2d.kZero
                : latchedFulcrumRobot.times(keepDash * 0.5);

        // Committed dash exit carry: sustains the archetype's distinct velocity into the driver's
        // live stick over exitBlendSeconds so a quick flick+tap preserves its full forward or
        // lateral displacement even after the thumb springs back to center.
        double exitCarryVx =
            keepDash * (dashDirField.getX() * dashSpeedMps)
                + progress * liveDesField.vxMetersPerSecond;
        double exitCarryVy =
            keepDash * (dashDirField.getY() * dashSpeedMps)
                + progress * liveDesField.vyMetersPerSecond;
        ChassisSpeeds blendedRobot =
            ChassisSpeeds.fromFieldRelativeSpeeds(
                new ChassisSpeeds(exitCarryVx, exitCarryVy, progress * out.omegaRadiansPerSecond),
                heading);

        if (progress >= 1.0) {
          Archetype doneArch = archetype;
          phase = Phase.DONE;
          archetype = Archetype.NONE;
          return new DodgeStep(blendedRobot, Translation2d.kZero, 0.0, doneArch, true);
        }
        return new DodgeStep(blendedRobot, blendedFulcrum, 0.0, archetype, false);
      }

      return new DodgeStep(out, Translation2d.kZero, 0.0, Archetype.NONE, true);
    }

    private void initializeReferenceAndLatch(
        ChassisSpeeds desiredRobot,
        ChassisState state,
        Rotation2d heading,
        boolean colliding,
        Translation2d liveStickField) {
      lastHeading = heading;
      ChassisSpeeds measFieldNow =
          ChassisSpeeds.fromRobotRelativeSpeeds(state.measuredSpeeds(), heading);
      Translation2d nowMeasVec =
          new Translation2d(measFieldNow.vxMetersPerSecond, measFieldNow.vyMetersPerSecond);
      Translation2d preFlickMeas =
          history != null
              ? history.preFlickMeasuredVelocity(nowMeasVec, kPreFlickLookbackTicks)
              : nowMeasVec;

      double refMeasSpeed = preFlickMeas.getNorm();
      double nowMeasSpeed = nowMeasVec.getNorm();
      double liveDesSpeed = liveStickField.getNorm();

      // Contact Parry: trigger on IMU collision OR genuine sustained stall against a defender/wall
      // (never on normal launch inertia from rest or stick reversals).
      boolean pinnedStall =
          history != null
              ? history.isPinned()
              : (liveDesSpeed > 1.5 && nowMeasSpeed < 0.35 * liveDesSpeed);
      if (colliding || pinnedStall) {
        lowSpeedBurst = false;
        if (refMeasSpeed >= kMovingSpeedThresholdMps) {
          refTravelDirField = preFlickMeas.div(refMeasSpeed);
        } else if (nowMeasSpeed >= kMovingSpeedThresholdMps) {
          refTravelDirField = nowMeasVec.div(nowMeasSpeed);
        } else if (liveDesSpeed > 0.20) {
          refTravelDirField = liveStickField.div(liveDesSpeed);
        } else {
          refTravelDirField = new Translation2d(heading.getCos(), heading.getSin());
        }
        archetype = Archetype.CONTACT_PARRY;
        configureContactParry(
            liveStickField, desiredRobot.omegaRadiansPerSecond, state.pose().getY(), heading);
        return;
      }

      // Standstill / slow-roll (< 0.65 m/s): burst-dash directly where the Left Stick points (or
      // away from the nearest sideline if the stick is neutral) instead of comparing the stick
      // against itself!
      if (refMeasSpeed < kMovingSpeedThresholdMps && nowMeasSpeed < kMovingSpeedThresholdMps) {
        lowSpeedBurst = true;
        Translation2d burstStick =
            history != null ? history.findStrongestStick(liveStickField, 10) : liveStickField;
        peakLowSpeedStickNorm = burstStick.getNorm();
        configureLowSpeedBurst(
            burstStick, desiredRobot.omegaRadiansPerSecond, state.pose().getY(), heading);
        return;
      }

      lowSpeedBurst = false;
      refTravelDirField =
          refMeasSpeed >= kMovingSpeedThresholdMps
              ? preFlickMeas.div(refMeasSpeed)
              : nowMeasVec.div(nowMeasSpeed);

      Translation2d peakStick =
          history != null
              ? history.findPeakFlickStick(
                  refTravelDirField, liveStickField, kPreFlickLookbackTicks)
              : liveStickField;
      peakFlickScore = InputHistory.flickScore(refTravelDirField, peakStick);
      configureMovingDodge(
          peakStick, desiredRobot.omegaRadiansPerSecond, state.pose().getY(), heading);
    }

    private void configureLowSpeedBurst(
        Translation2d stickField, double manualOmega, double fieldY, Rotation2d heading) {
      double stickSpd = stickField.getNorm();
      double hx = heading.getCos();
      double hy = heading.getSin();

      if (stickSpd >= 0.20) {
        archetype = Archetype.WAVE_DASH;
        dashDirField = stickField.div(stickSpd);
        dashSpeedMps = maxModuleSpeedMps * cfg.standstillBurstSpeedFraction;
        double cross = hx * dashDirField.getY() - hy * dashDirField.getX();
        if (Math.abs(cross) > 0.14) {
          jukeLeft = Math.signum(cross);
        } else if (Math.abs(manualOmega) > 0.8) {
          jukeLeft = -Math.signum(manualOmega);
        } else {
          jukeLeft = fieldY <= 0.5 * cfg.fieldWidthMeters ? 1.0 : -1.0;
        }
        spinSign = -jukeLeft;
        latchedFulcrumRobot = Translation2d.kZero;
        minArcRad = Units.degreesToRadians(40.0);
        maxArcRad = Units.degreesToRadians(80.0);
      } else {
        // Stick left neutral at standstill: crisp lateral dodge away from nearest wall.
        archetype = Archetype.MATADOR_CUT;
        double awayY = fieldY <= 0.5 * cfg.fieldWidthMeters ? 1.0 : -1.0;
        dashDirField = new Translation2d(0.0, awayY);
        dashSpeedMps = maxModuleSpeedMps * (cfg.standstillBurstSpeedFraction * 0.92);
        jukeLeft = awayY;
        spinSign = -jukeLeft;
        latchedFulcrumRobot = Translation2d.kZero;
        minArcRad = Units.degreesToRadians(45.0);
        maxArcRad = Units.degreesToRadians(85.0);
      }
    }

    private void configureContactParry(
        Translation2d stickField, double manualOmega, double fieldY, Rotation2d heading) {
      double fx = refTravelDirField.getX();
      double fy = refTravelDirField.getY();
      double nx = -fy;
      double ny = fx;

      jukeLeft = resolveJukeSide(fx, fy, nx, ny, stickField, manualOmega, fieldY);
      spinSign = -jukeLeft;
      latchedFulcrumRobot =
          selectCornerModule(fx + 0.95 * jukeLeft * nx, fy + 0.95 * jukeLeft * ny, heading)
              .times(cfg.parryFulcrumScale);

      double ang = Units.degreesToRadians(80.0);
      dashDirField =
          new Translation2d(
              fx * Math.cos(ang) + jukeLeft * nx * Math.sin(ang),
              fy * Math.cos(ang) + jukeLeft * ny * Math.sin(ang));
      dashSpeedMps = maxModuleSpeedMps * cfg.parryGlideSpeedFraction;
      minArcRad = cfg.quickCutAngleRad * 1.15;
      maxArcRad = cfg.parryMaxAngleRad;
    }

    private void configureMovingDodge(
        Translation2d stickField, double manualOmega, double fieldY, Rotation2d heading) {
      double fx = refTravelDirField.getX();
      double fy = refTravelDirField.getY();
      double nx = -fy;
      double ny = fx;
      double stickSpd = stickField.getNorm();

      jukeLeft = resolveJukeSide(fx, fy, nx, ny, stickField, manualOmega, fieldY);
      spinSign = -jukeLeft;

      double stickAngleRad = 0.0;
      if (stickSpd > 0.22) {
        double dot = (fx * stickField.getX() + fy * stickField.getY()) / stickSpd;
        stickAngleRad = Math.acos(MathUtil.clamp(dot, -1.0, 1.0));
      }

      if (stickSpd > 0.22
          && stickAngleRad >= Units.degreesToRadians(8.0)
          && stickAngleRad < kWaveDashMaxAngleRad) {
        // ARCHETYPE 1: WAVE-DASH (Shallow Forward-Diagonal Flick 8..55 deg)
        // High-speed diagonal lane-slash keeping ~94% linear top speed + sleek 35-50 deg snap.
        archetype = Archetype.WAVE_DASH;
        double slashAngle = Units.degreesToRadians(28.0);
        dashDirField =
            new Translation2d(
                fx * Math.cos(slashAngle) + jukeLeft * nx * Math.sin(slashAngle),
                fy * Math.cos(slashAngle) + jukeLeft * ny * Math.sin(slashAngle));
        dashSpeedMps = maxModuleSpeedMps * cfg.waveDashSpeedFraction;
        latchedFulcrumRobot = Translation2d.kZero;
        minArcRad = Units.degreesToRadians(32.0);
        maxArcRad = cfg.waveDashAngleRad;
      } else {
        // ARCHETYPE 2: MATADOR CUT (Sideways / Wide Flick >=55 deg, or Straight-Ahead Sideline
        // Assist): plants the FRONT escape corner, checks forward lunge, and vaults sideways!
        archetype = Archetype.MATADOR_CUT;
        latchedFulcrumRobot =
            selectCornerModule(fx + 0.95 * jukeLeft * nx, fy + 0.95 * jukeLeft * ny, heading)
                .times(cfg.vaultFulcrumScale);
        double cutAngle = Units.degreesToRadians(100.0);
        dashDirField =
            new Translation2d(
                fx * Math.cos(cutAngle) + jukeLeft * nx * Math.sin(cutAngle),
                fy * Math.cos(cutAngle) + jukeLeft * ny * Math.sin(cutAngle));
        dashSpeedMps = maxModuleSpeedMps * cfg.vaultGlideSpeedFraction;
        minArcRad = cfg.quickCutAngleRad;
        maxArcRad = cfg.vaultMaxAngleRad;
      }
    }

    private double resolveJukeSide(
        double fx,
        double fy,
        double nx,
        double ny,
        Translation2d stickField,
        double manualOmega,
        double fieldY) {
      double stickSpd = stickField.getNorm();
      double cross = fx * stickField.getY() - fy * stickField.getX();
      double sinOffset = stickSpd > 0.20 ? cross / stickSpd : 0.0;
      if (Math.abs(sinOffset) > 0.14) {
        return Math.signum(sinOffset);
      }
      if (Math.abs(manualOmega) > 1.2) {
        return -Math.signum(manualOmega);
      }
      double toCenterY = (0.5 * cfg.fieldWidthMeters) - fieldY;
      double centerDotLeft = ny * toCenterY;
      return Math.abs(centerDotLeft) > 0.05 ? Math.signum(centerDotLeft) : 1.0;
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
   * Builds an edge-triggered dodge command (bind with {@code button.onTrue(...)}).
   *
   * @param chassis swerve chassis
   * @param holdButton supplier returning true while the dodge button remains held
   * @param rumbleOutput optional haptic feedback consumer in {@code [0, 1]} (nullable)
   * @param config dodge tuning parameters
   * @return command executing one complete dodge arc + committed exit carry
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
          new Engine(
              chassis.getProfile().moduleLocations(),
              chassis.getMaxModuleSpeed(),
              cfg,
              chassis.getDodgeInputHistory());
    }

    @Override
    public void initialize() {
      wasHeld = holdButton.getAsBoolean();
      engine.start(chassis.getEstimatedPose().getRotation());
    }

    @Override
    public void execute() {
      boolean held = holdButton.getAsBoolean();
      if (held && !wasHeld) {
        engine.notifyButtonPressed(chassis.getEstimatedPose().getRotation());
      }
      wasHeld = held;

      if (engine.isFinished()) {
        return;
      }
      chassis.addSpeedModifier(
          (desired, state) -> {
            DodgeStep s = engine.step(desired, state, chassis.isColliding(), held);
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
