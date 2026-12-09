// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.subsystems.swerve.dynamics.ChassisProfile;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import java.util.Objects;

/**
 * Zero-tuning physics-derived Proximate Time-Optimal Servo (PTOS) heading controller.
 *
 * <p>Instead of hand-tuned linear {@code kP / kD} gains (which crawl on medium turns, overshoot on
 * large snaps or low-grip carpet, and chatter when feeding velocity derivative back into a velocity
 * loop), {@link #fromProfile(ChassisProfile)} derives every parameter directly from CAD geometry,
 * mass/MOI, motor braking capability, steer bandwidth, live carpet grip {@code mu}, and current
 * chassis translation:
 *
 * <ul>
 *   <li><b>Large &amp; Medium Angles:</b> Follows the exact {@code C^1}-continuous square-root
 *       braking curve {@code sqrt(2 * alpha_brake * (|e_pred| - 0.5 * e_L))}, automatically
 *       derating {@code alpha_brake} when tire grip is shared with linear translation or cornering.
 *   <li><b>Small Angles ({@code |e_pred| <= e_L}):</b> Transitions with continuous value and slope
 *       into a critically-damped linear core derived from the closed-loop steer + sample time
 *       constant {@code tau_eff}, down to a sub-half-degree rest stiction threshold.
 *   <li><b>Moving-Target Tracking:</b> Combines 1st-order angular-rate feedforward {@code omega_ff}
 *       with 2nd-order angular-acceleration phase lead {@code tau_eff * alpha_ff} for zero-lag
 *       tracking while translating past a target.
 * </ul>
 */
public final class HeadingController {
  private static final double kDefaultStictionRad = Units.degreesToRadians(0.40);

  private final ChassisProfile profile;
  private final double avgModuleRadiusM;
  private final double maxModuleRadiusM;
  private final double maxWheelSpeedMps;
  private final double statorForceLimitN;
  private final double maxOmegaRadPerSec;
  private final double tauEffSeconds;
  private final double kP;
  private final double tauLeadSeconds;
  private final double fixedAlphaBrakeRadPerSec2;
  private final double toleranceRadians;

  /**
   * Builds a zero-tuning physics-derived PTOS heading controller from {@code profile}. Called
   * automatically by {@link SwerveChassisConfig}; use directly if building a custom heading lock
   * command outside {@link SwerveChassis}.
   *
   * @param profile physical drivetrain specification
   * @return physics-derived heading controller
   */
  public static HeadingController fromProfile(ChassisProfile profile) {
    Objects.requireNonNull(profile, "profile");
    Translation2d[] locs = profile.moduleLocations();
    double sumR = 0.0;
    double maxR = 0.0;
    for (Translation2d loc : locs) {
      double r = loc.getNorm();
      sumR += r;
      maxR = Math.max(maxR, r);
    }
    double avgR = locs.length > 0 ? sumR / locs.length : 0.38;
    maxR = Math.max(0.15, maxR);
    double maxWheelSpd = Math.max(0.5, profile.maxModuleSpeedMetersPerSec());
    double statorForce = profile.maxMotorForceNewtons(0.0, 12.0, false);
    double maxOmega = Math.max(1.5, 0.88 * (maxWheelSpd / maxR));

    // Closed-loop rotational velocity time constant: loop + CAN ZOH (~28 ms) + module steer lag.
    double tauEff =
        MathUtil.clamp(0.028 + 0.48 / Math.max(6.0, profile.maxAzimuthRadPerSec()), 0.036, 0.090);
    // Critically-damped small-angle core (zeta ~= 0.96, discrete velocity loop gain kD = 0.22 << 1
    // so neither Nyquist velocity poles nor delayed vision updates can ring).
    double kD = 0.22;
    double zeta = 0.96;
    double derivedKp = ((1.0 + kD) * (1.0 + kD)) / (4.0 * zeta * zeta * tauEff);
    double tauLead = kD / derivedKp;

    return new HeadingController(
        profile,
        avgR,
        maxR,
        maxWheelSpd,
        statorForce,
        maxOmega,
        tauEff,
        derivedKp,
        tauLead,
        0.0,
        kDefaultStictionRad);
  }

  /**
   * Creates a physics-derived controller using default swerve CAD parameters. Useful for quick
   * prototyping or standalone tests when a full {@link ChassisProfile} is not constructed.
   */
  public HeadingController() {
    this(fromProfile(ChassisProfile.builder().build()));
  }

  /**
   * Constructs a PTOS heading controller with explicit hand-tuned small-angle gains and angular
   * speed cap. Use this only if you need to override the automatic CAD-derived response via {@link
   * SwerveChassisConfig.Builder#headingController(HeadingController)} or in unit tests.
   *
   * @param kP small-angle proportional gain in {@code (rad/s) / rad}
   * @param kD discrete velocity lead gain (clamped to {@code [0.0, 0.35]})
   * @param maxOmegaRadPerSec maximum commanded angular velocity magnitude, in rad/s
   * @param toleranceRadians deadband below which rest output drops to zero, in radians
   */
  public HeadingController(
      double kP, double kD, double maxOmegaRadPerSec, double toleranceRadians) {
    double cleanKp = Math.max(0.5, kP);
    double maxOm = Math.max(0.5, maxOmegaRadPerSec);
    double safeKd = MathUtil.clamp(kD, 0.0, 0.35);
    double tauLead = safeKd / cleanKp;
    double tauEff = 0.042;
    this.profile = null;
    this.avgModuleRadiusM = 0.38;
    this.maxModuleRadiusM = 0.38;
    this.maxWheelSpeedMps = maxOm * 0.38 / 0.88;
    this.statorForceLimitN = 2000.0;
    this.maxOmegaRadPerSec = maxOm;
    this.tauEffSeconds = tauEff;
    this.kP = cleanKp;
    this.tauLeadSeconds = tauLead;
    this.fixedAlphaBrakeRadPerSec2 = 18.0;
    this.toleranceRadians = Math.max(0.0, toleranceRadians);
  }

  /** Copy constructor used by {@link #fromProfile(ChassisProfile)} to clone internal state. */
  private HeadingController(HeadingController other) {
    this(
        other.profile,
        other.avgModuleRadiusM,
        other.maxModuleRadiusM,
        other.maxWheelSpeedMps,
        other.statorForceLimitN,
        other.maxOmegaRadPerSec,
        other.tauEffSeconds,
        other.kP,
        other.tauLeadSeconds,
        other.fixedAlphaBrakeRadPerSec2,
        other.toleranceRadians);
  }

  /** Internal full-parameter constructor shared by profile-derived and manual factories. */
  private HeadingController(
      ChassisProfile profile,
      double avgModuleRadiusM,
      double maxModuleRadiusM,
      double maxWheelSpeedMps,
      double statorForceLimitN,
      double maxOmegaRadPerSec,
      double tauEffSeconds,
      double kP,
      double tauLeadSeconds,
      double fixedAlphaBrakeRadPerSec2,
      double toleranceRadians) {
    this.profile = profile;
    this.avgModuleRadiusM = avgModuleRadiusM;
    this.maxModuleRadiusM = maxModuleRadiusM;
    this.maxWheelSpeedMps = maxWheelSpeedMps;
    this.statorForceLimitN = statorForceLimitN;
    this.maxOmegaRadPerSec = maxOmegaRadPerSec;
    this.tauEffSeconds = tauEffSeconds;
    this.kP = kP;
    this.tauLeadSeconds = tauLeadSeconds;
    this.fixedAlphaBrakeRadPerSec2 = fixedAlphaBrakeRadPerSec2;
    this.toleranceRadians = toleranceRadians;
  }

  /**
   * Computes the physics-derived PTOS angular velocity command (rad/s) given live {@link
   * ChassisState}, 200 Hz gyro angular velocity, target heading, first/second-order target
   * derivatives, and live carpet friction estimate. Called by {@link
   * SwerveChassis#calculateHeadingOmega} for grip-aware and translation-aware aiming.
   *
   * @param state fresh chassis state for the current loop
   * @param measuredOmegaRadPerSec measured chassis yaw rate (rad/s)
   * @param targetHeading desired field-relative heading
   * @param targetOmegaFeedforwardRadPerSec first-order target angular-rate feedforward (rad/s)
   * @param targetAlphaFeedforwardRadPerSec2 second-order target angular-acceleration feedforward
   *     (rad/s^2)
   * @param currentGripMu live carpet coefficient of friction {@code mu}
   * @return commanded chassis angular velocity, in rad/s
   */
  public double calculate(
      ChassisState state,
      double measuredOmegaRadPerSec,
      Rotation2d targetHeading,
      double targetOmegaFeedforwardRadPerSec,
      double targetAlphaFeedforwardRadPerSec2,
      double currentGripMu) {
    ChassisSpeeds spd = state.measuredSpeeds();
    ChassisAccels acc = state.measuredAccels();
    double linSpeed = HeadingControlMath.norm(spd.vxMetersPerSecond, spd.vyMetersPerSecond);
    double linAccel =
        acc != null
            ? HeadingControlMath.norm(acc.axMetersPerSecondSquared, acc.ayMetersPerSecondSquared)
            : 0.0;
    if (!Double.isFinite(linAccel)) {
      linAccel = 0.0;
    }

    double alphaBrake = computeAvailableBrakeAlpha(currentGripMu, linSpeed, linAccel);
    double omegaCap =
        profile != null
            ? MathUtil.clamp(
                (maxWheelSpeedMps - 0.45 * linSpeed) / maxModuleRadiusM,
                0.35 * maxOmegaRadPerSec,
                maxOmegaRadPerSec)
            : maxOmegaRadPerSec;

    return calculateInternal(
        state.pose().getRotation(),
        measuredOmegaRadPerSec,
        targetHeading,
        targetOmegaFeedforwardRadPerSec,
        targetAlphaFeedforwardRadPerSec2,
        alphaBrake,
        omegaCap);
  }

  /**
   * Computes the commanded chassis angular velocity (rad/s) to track {@code targetHeading} with an
   * optional moving-target angular-rate feedforward, assuming default carpet grip. Use this when
   * invoking {@code HeadingController} outside a full {@link ChassisState} loop.
   *
   * @param currentHeading current robot field heading
   * @param measuredOmegaRadPerSec measured chassis yaw rate (rad/s)
   * @param targetHeading desired field-relative heading
   * @param targetOmegaFeedforwardRadPerSec target angular-rate feedforward (rad/s)
   * @return commanded chassis angular velocity, in rad/s
   */
  public double calculate(
      Rotation2d currentHeading,
      double measuredOmegaRadPerSec,
      Rotation2d targetHeading,
      double targetOmegaFeedforwardRadPerSec) {
    double alphaBrake = computeAvailableBrakeAlpha(ChassisProfile.kDefaultCoF, 0.0, 0.0);
    return calculateInternal(
        currentHeading,
        measuredOmegaRadPerSec,
        targetHeading,
        targetOmegaFeedforwardRadPerSec,
        0.0,
        alphaBrake,
        maxOmegaRadPerSec);
  }

  /**
   * Computes the commanded chassis angular velocity (rad/s) to snap to a stationary {@code
   * targetHeading} with zero feedforward. Use this for simple fixed-angle snap logic when a full
   * {@link ChassisState} is not needed.
   *
   * @param currentHeading current robot field heading
   * @param measuredOmegaRadPerSec measured chassis yaw rate (rad/s)
   * @param targetHeading desired field-relative heading
   * @return commanded chassis angular velocity, in rad/s
   */
  public double calculate(
      Rotation2d currentHeading, double measuredOmegaRadPerSec, Rotation2d targetHeading) {
    return calculate(currentHeading, measuredOmegaRadPerSec, targetHeading, 0.0);
  }

  /** Evaluates deadband, lead-predicted PTOS feedback, and rate/accel feedforward (rad/s). */
  private double calculateInternal(
      Rotation2d currentHeading,
      double measuredOmegaRadPerSec,
      Rotation2d targetHeading,
      double omegaFf,
      double alphaFf,
      double alphaBrake,
      double omegaCap) {
    double errorRad = MathUtil.angleModulus(targetHeading.minus(currentHeading).getRadians());
    double cleanOmegaFf = Double.isFinite(omegaFf) ? omegaFf : 0.0;
    double cleanAlphaFf =
        Double.isFinite(alphaFf)
            ? MathUtil.clamp(alphaFf, -0.60 * alphaBrake, 0.60 * alphaBrake)
            : 0.0;
    double cleanMeasOmega = Double.isFinite(measuredOmegaRadPerSec) ? measuredOmegaRadPerSec : 0.0;

    if (Math.abs(errorRad) <= toleranceRadians
        && Math.abs(cleanOmegaFf) < 0.02
        && Math.abs(cleanAlphaFf) < 0.05
        && Math.abs(cleanMeasOmega) < 0.08) {
      return 0.0;
    }

    double predError = errorRad - tauLeadSeconds * (cleanMeasOmega - cleanOmegaFf);
    double fbOmega = HeadingControlMath.ptosFeedbackOmega(predError, kP, alphaBrake);
    double out = fbOmega + cleanOmegaFf + tauEffSeconds * cleanAlphaFf;
    return MathUtil.clamp(out, -omegaCap, omegaCap);
  }

  /** Computes grip- and translation-derated angular braking deceleration, in rad/s^2. */
  private double computeAvailableBrakeAlpha(
      double currentGripMu, double linearSpeedMps, double linearAccelMps2) {
    if (profile == null) {
      return fixedAlphaBrakeRadPerSec2;
    }
    double mu =
        MathUtil.clamp(
            Double.isFinite(currentGripMu) ? currentGripMu : profile.defaultCoF(), 0.35, 1.60);
    double maxLinAccel = mu * ChassisProfile.kGravityMps2;
    Translation3d com = profile.currentCenterOfMass();
    if (com.getZ() > 1e-3) {
      double minSpan = profile.minSupportMarginMeters(com);
      if (minSpan > 1e-3) {
        double antiTip = ChassisProfile.kGravityMps2 * (minSpan / com.getZ()) * 0.88;
        maxLinAccel = Math.min(maxLinAccel, antiTip);
      }
    }
    double mass = profile.massKg();
    double moi = Math.max(0.5, profile.moiKgM2());
    double wheelForce = Math.min(0.96 * mass * maxLinAccel * 0.25, statorForceLimitN);
    double idealAlpha = (4.0 * wheelForce * avgModuleRadiusM) / moi;

    double uLin = MathUtil.clamp(linearAccelMps2 / Math.max(1.0, maxLinAccel), 0.0, 0.90);
    double sVel = MathUtil.clamp(linearSpeedMps / maxWheelSpeedMps, 0.0, 0.92);
    double transScale = HeadingControlMath.translationBrakeScale(uLin, sVel);
    return MathUtil.clamp(0.46 * idealAlpha * transScale, 4.0, 32.0);
  }
}
