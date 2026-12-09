// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;

/**
 * Package-private AprilTag vision gating and Joseph-form EKF fusion step owned by {@link
 * SlipAwarePoseEstimator}.
 */
final class VisionFusion {
  private static final double kSingleTagHighAmbiguityCutoff = 0.65;

  private int consecutiveGateRejects;

  private final double[] measR = new double[9];
  private final double[] measREff = new double[9];
  private final double[] measS = new double[9];
  private final double[] measSInv = new double[9];
  private final double[] measK = new double[9];
  private final double[] scratch1 = new double[9];
  private final double[] scratch2 = new double[9];
  private final double[] scratch3 = new double[9];
  private final double[] scratchCamField = new double[4];
  private final double[] scratchUnitRay = new double[2];
  private final double[] scratchSigmas = new double[3];
  private final double[] scratchHb = new double[6];
  private final double[] scratchInnov = new double[3];
  private final double[] scratchDeltaPose = new double[3];

  /** Constructs a vision fusion engine with preallocated scratch buffers. */
  VisionFusion() {}

  /** Clears the consecutive Euclidean gate rejection counter used for crash recovery. */
  void resetGateCounter() {
    consecutiveGateRejects = 0;
  }

  /**
   * Attempts to gate and fuse {@code pkt} into {@code snap} in place, optionally updating the
   * camera's online mounting bias on initial arrival.
   *
   * @param snap target historical or live snapshot mutated in place when accepted
   * @param pkt incoming vision observation
   * @param isInitialFusion {@code true} on first fusion, {@code false} during historical replay
   * @param cfg active estimator configuration
   * @param biasLearner online camera mounting bias state
   * @return {@code true} if the observation passed all gates and updated {@code snap}
   */
  boolean fuseIntoSnapshot(
      PoseHistory.Snapshot snap,
      VisionMeasurement pkt,
      boolean isInitialFusion,
      SlipAwarePoseEstimator.Config cfg,
      CameraBiasLearner biasLearner) {
    if (isSingleTagAmbiguous(pkt)) {
      return false;
    }
    double dist = computeGeometryAndBiasJacobian(snap, pkt, cfg);
    if (dist < 0.0) {
      return false;
    }

    boolean hasClean3dHeading = pkt.headingTrusted() && pkt.tagCount() >= 2;
    CameraBiasLearner.Slot slot = biasLearner.ensureSlot(pkt.cameraId(), cfg);
    buildCovarianceAndInnovation(snap, pkt, slot, dist, hasClean3dHeading, cfg);

    if (!passPositionGate(snap, pkt, isInitialFusion, cfg)) {
      return false;
    }
    double mahaSq = checkAndInflateMahalanobis(snap, cfg);
    if (!Double.isFinite(mahaSq)) {
      return false;
    }
    if (biasLearner.shouldLearn(isInitialFusion, snap, pkt, mahaSq, cfg)) {
      biasLearner.update(slot, snap, pkt.pose(), hasClean3dHeading, scratchHb, measR, cfg);
    }

    applyKalmanUpdate(snap);
    return true;
  }

  /** Rejects single-tag unconstrained PnP frames with extreme ambiguity. */
  private boolean isSingleTagAmbiguous(VisionMeasurement pkt) {
    return pkt.tagCount() == 1
        && pkt.yawLatencySeconds() == 0.0
        && pkt.ambiguity() > kSingleTagHighAmbiguityCutoff;
  }

  /**
   * Computes camera field pose, line-of-sight unit ray, effective tag distance, and the 2x3 bias
   * Jacobian; returns {@code -1.0} if rejected by the single-tag max-distance cutoff.
   */
  private double computeGeometryAndBiasJacobian(
      PoseHistory.Snapshot snap, VisionMeasurement pkt, SlipAwarePoseEstimator.Config cfg) {
    VisionGateMath.computeCameraFieldPose(
        snap.x,
        snap.y,
        snap.thetaRad,
        pkt.robotToCamera().getX(),
        pkt.robotToCamera().getY(),
        scratchCamField);
    double cosTheta = scratchCamField[0];
    double sinTheta = scratchCamField[1];

    double geometricDist =
        PoseFilterMath.computeLineOfSight(
            scratchCamField[2],
            scratchCamField[3],
            pkt.tagCentroidField(),
            pkt.avgTagDistanceMeters(),
            snap.thetaRad,
            pkt.robotToCamera().getRotation().getRadians(),
            scratchUnitRay);
    double rawDist = pkt.avgTagDistanceMeters() > 0.0 ? pkt.avgTagDistanceMeters() : geometricDist;
    if (pkt.tagCount() == 1
        && cfg.maxSingleTagDistanceMeters > 0.0
        && rawDist > cfg.maxSingleTagDistanceMeters) {
      return -1.0;
    }

    double dist = Math.max(cfg.visionMinDistanceMeters, rawDist);
    boolean hasClean3dHeading = pkt.headingTrusted() && pkt.tagCount() >= 2;
    double ucx = -scratchUnitRay[1];
    double ucy = scratchUnitRay[0];
    scratchHb[0] = cosTheta;
    scratchHb[1] = -sinTheta;
    scratchHb[2] = hasClean3dHeading ? 0.0 : -dist * ucx;
    scratchHb[3] = sinTheta;
    scratchHb[4] = cosTheta;
    scratchHb[5] = hasClean3dHeading ? 0.0 : -dist * ucy;
    return dist;
  }

  /** Shapes anisotropic measurement covariance {@code measR} and bias-corrected innovation. */
  private void buildCovarianceAndInnovation(
      PoseHistory.Snapshot snap,
      VisionMeasurement pkt,
      CameraBiasLearner.Slot slot,
      double dist,
      boolean hasClean3dHeading,
      SlipAwarePoseEstimator.Config cfg) {
    computeSigmas(snap, pkt, dist, hasClean3dHeading, cfg);
    PoseFilterMath.buildVisionMeasurementCovariance(
        scratchUnitRay[0],
        scratchUnitRay[1],
        scratchSigmas[0] * scratchSigmas[0],
        scratchSigmas[1] * scratchSigmas[1],
        scratchSigmas[2],
        scratchHb[0],
        scratchHb[1],
        scratchHb[2],
        scratchHb[3],
        scratchHb[4],
        scratchHb[5],
        slot.P,
        cfg.applyCameraOffsets,
        measR);

    double applyScale = cfg.applyCameraOffsets ? 1.0 : 0.0;
    double shiftX =
        applyScale * (scratchHb[0] * slot.bx + scratchHb[1] * slot.by + scratchHb[2] * slot.byaw);
    double shiftY =
        applyScale * (scratchHb[3] * slot.bx + scratchHb[4] * slot.by + scratchHb[5] * slot.byaw);
    Pose2d rawMeas = pkt.pose();
    double zCorrTh =
        hasClean3dHeading
            ? MathUtil.angleModulus(rawMeas.getRotation().getRadians() - applyScale * slot.byaw)
            : snap.thetaRad;
    scratchInnov[0] = (rawMeas.getX() - shiftX) - snap.x;
    scratchInnov[1] = (rawMeas.getY() - shiftY) - snap.y;
    scratchInnov[2] = MathUtil.angleModulus(zCorrTh - snap.thetaRad);
  }

  /** Computes 1-sigma range, cross-range, and heading noise into {@code scratchSigmas}. */
  private void computeSigmas(
      PoseHistory.Snapshot snap,
      VisionMeasurement pkt,
      double dist,
      boolean hasClean3dHeading,
      SlipAwarePoseEstimator.Config cfg) {
    VisionGateMath.computeVisionSigmas(
        dist,
        pkt.tagCount(),
        pkt.ambiguity(),
        cfg.visionTrustScale * pkt.trustScale(),
        snap.omegaRadPerSec,
        pkt.yawLatencySeconds(),
        hasClean3dHeading,
        cfg.visionRangeNoiseBaseMeters,
        cfg.visionRangeNoisePerMeterSquared,
        cfg.visionCrossNoiseBaseMeters,
        cfg.visionCrossNoisePerMeterSquared,
        cfg.visionHeadingNoiseBaseRadians,
        cfg.visionHeadingNoisePerMeterSquared,
        scratchSigmas);
  }

  /** Evaluates the Euclidean position gate and handles post-crash covariance recovery. */
  private boolean passPositionGate(
      PoseHistory.Snapshot snap,
      VisionMeasurement pkt,
      boolean isInitialFusion,
      SlipAwarePoseEstimator.Config cfg) {
    if (!isInitialFusion) {
      return true;
    }
    double posErrNorm = VisionGateMath.innovationNormMeters(scratchInnov[0], scratchInnov[1]);
    double posGate =
        VisionGateMath.computePositionGateMeters(
            snap.P[0],
            snap.P[4],
            cfg.positionGateMinMeters,
            cfg.positionGateSigmas,
            cfg.positionGateMarginMeters);
    if (posErrNorm <= posGate) {
      consecutiveGateRejects = 0;
      return true;
    }
    consecutiveGateRejects++;
    if (consecutiveGateRejects >= cfg.recoveryConsecutiveRejects
        && pkt.ambiguity() < cfg.recoveryMaxAmbiguity) {
      double inflate = posErrNorm * posErrNorm;
      snap.P[0] += inflate;
      snap.P[4] += inflate;
      consecutiveGateRejects = 0;
      return true;
    }
    return false;
  }

  /**
   * Evaluates the hard Mahalanobis gate and applies Huber-like soft covariance inflation; returns
   * {@code Double.NaN} when rejected or singular.
   */
  private double checkAndInflateMahalanobis(
      PoseHistory.Snapshot snap, SlipAwarePoseEstimator.Config cfg) {
    double mahaSq =
        PoseFilterMath.computeMahalanobisSquared(
            snap.P, measR, scratchInnov[0], scratchInnov[1], scratchInnov[2], measS, measSInv);
    if (!Double.isFinite(mahaSq) || mahaSq > cfg.maxMahalanobisSquared) {
      return Double.NaN;
    }
    if (mahaSq > cfg.softMahalanobisSquared) {
      double scale =
          VisionGateMath.computeSoftInflationScale(
              mahaSq, cfg.softMahalanobisSquared, cfg.softMahalanobisInflation);
      Mat3.scale(measR, scale, measREff);
      Mat3.add(snap.P, measREff, measS);
      if (!Mat3.invert(measS, measSInv)) {
        return Double.NaN;
      }
    } else {
      Mat3.copy(measR, measREff);
    }
    return mahaSq;
  }

  /** Applies the Joseph-form Kalman pose and covariance update to {@code snap}. */
  private void applyKalmanUpdate(PoseHistory.Snapshot snap) {
    PoseFilterMath.applyKalmanPoseUpdate(
        snap.P,
        measSInv,
        measREff,
        scratchInnov[0],
        scratchInnov[1],
        scratchInnov[2],
        measK,
        scratch1,
        scratch2,
        scratch3,
        scratchDeltaPose);
    snap.x += scratchDeltaPose[0];
    snap.y += scratchDeltaPose[1];
    snap.thetaRad = MathUtil.angleModulus(snap.thetaRad + scratchDeltaPose[2]);
  }
}
