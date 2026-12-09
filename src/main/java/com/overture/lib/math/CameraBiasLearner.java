// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorParam.BoolParam;
import com.overture.lib.math.PoseEstimatorParam.DoubleParam;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import java.util.Arrays;

/**
 * Package-private online per-camera mounting offset learner owned by {@link
 * SlipAwarePoseEstimator}.
 */
final class CameraBiasLearner {
  /** Per-camera learned mounting bias state and 3x3 covariance. */
  static final class Slot {
    double bx;
    double by;
    double byaw;
    final double[] P = new double[9];

    /** Constructs an uninitialized camera bias slot. */
    Slot() {}

    /**
     * Zeros the learned offset and restores diagonal prior variance.
     *
     * @param posStdDev initial 1-sigma X/Y offset uncertainty, in meters
     * @param yawStdDev initial 1-sigma yaw offset uncertainty, in radians
     */
    void reset(double posStdDev, double yawStdDev) {
      bx = 0.0;
      by = 0.0;
      byaw = 0.0;
      Mat3.setZero(P);
      P[0] = posStdDev * posStdDev;
      P[4] = posStdDev * posStdDev;
      P[8] = yawStdDev * yawStdDev;
    }
  }

  private Slot[] slots;
  private final PoseFilterMath.BiasScratch scratch = new PoseFilterMath.BiasScratch();
  private final double[] scratchBiasVec = new double[3];
  private final double[] scratchRawRes = new double[3];

  /**
   * Constructs the camera bias learner with preallocated slots initialized to the prior covariance.
   *
   * @param initialSlotCount number of preallocated camera slots
   * @param posStdDev initial 1-sigma X/Y offset prior, in meters
   * @param yawStdDev initial 1-sigma yaw offset prior, in radians
   */
  CameraBiasLearner(int initialSlotCount, double posStdDev, double yawStdDev) {
    this.slots = new Slot[initialSlotCount];
    for (int i = 0; i < initialSlotCount; i++) {
      this.slots[i] = new Slot();
      this.slots[i].reset(posStdDev, yawStdDev);
    }
  }

  /**
   * Ensures a slot exists for {@code cameraId}, expanding capacity geometrically if needed.
   *
   * @param cameraId non-negative camera index
   * @param cfg active estimator configuration supplying initial prior std-devs
   * @return slot for {@code cameraId}
   */
  Slot ensureSlot(int cameraId, SlipAwarePoseEstimator.Config cfg) {
    int id = Math.max(0, cameraId);
    if (id >= slots.length) {
      int oldLen = slots.length;
      int newLen = Math.max(id + 1, oldLen * 2);
      slots = Arrays.copyOf(slots, newLen);
      for (int i = oldLen; i < newLen; i++) {
        slots[i] = new Slot();
        slots[i].reset(
            cfg.get(DoubleParam.INITIAL_CAMERA_OFFSET_STD_DEV_M),
            cfg.get(DoubleParam.INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD));
      }
    }
    return slots[id];
  }

  /**
   * Returns the learned offset for {@code cameraId}, or {@link
   * SlipAwarePoseEstimator.CameraOffset#ZERO} if not yet allocated.
   *
   * @param cameraId 0-based camera index
   * @return learned offset in robot coordinates
   */
  SlipAwarePoseEstimator.CameraOffset getOffset(int cameraId) {
    if (cameraId < 0 || cameraId >= slots.length) {
      return SlipAwarePoseEstimator.CameraOffset.ZERO;
    }
    Slot slot = slots[cameraId];
    return new SlipAwarePoseEstimator.CameraOffset(slot.bx, slot.by, slot.byaw);
  }

  /**
   * Resets all allocated camera offsets to zero with fresh prior covariance.
   *
   * @param cfg active estimator configuration supplying initial prior std-devs
   */
  void resetAll(SlipAwarePoseEstimator.Config cfg) {
    for (Slot slot : slots) {
      slot.reset(
          cfg.get(DoubleParam.INITIAL_CAMERA_OFFSET_STD_DEV_M),
          cfg.get(DoubleParam.INITIAL_CAMERA_YAW_OFFSET_STD_DEV_RAD));
    }
  }

  /**
   * Checks whether current localization confidence, innovation, ambiguity, and spin rate permit
   * safely updating this camera's mounting offset.
   *
   * @param isInitialFusion {@code true} on first arrival (false during historical replay)
   * @param snap snapshot being updated
   * @param pkt incoming vision observation
   * @param mahaSq Mahalanobis squared innovation
   * @param cfg active estimator configuration
   * @return {@code true} if the camera offset should be updated
   */
  boolean shouldLearn(
      boolean isInitialFusion,
      PoseHistory.Snapshot snap,
      VisionMeasurement pkt,
      double mahaSq,
      SlipAwarePoseEstimator.Config cfg) {
    double posUncertTrace = snap.P[0] + snap.P[4];
    return isInitialFusion
        && cfg.get(BoolParam.LEARN_CAMERA_OFFSETS)
        && posUncertTrace < cfg.get(DoubleParam.CAMERA_LEARN_MAX_POS_VAR_M2)
        && mahaSq < cfg.get(DoubleParam.CAMERA_LEARN_MAX_MAHALANOBIS_SQ)
        && pkt.ambiguity() < cfg.get(DoubleParam.CAMERA_LEARN_MAX_AMBIGUITY)
        && Math.abs(snap.omegaRadPerSec) < cfg.get(DoubleParam.CAMERA_LEARN_MAX_TURN_RATE_RPS);
  }

  /**
   * Runs one damped EKF update on {@code slot} using the raw vision-minus-snapshot pose residual.
   *
   * @param slot camera bias state slot to update
   * @param snap snapshot prior state and covariance
   * @param rawMeas unshifted vision pose measurement
   * @param hasClean3dHeading {@code true} when vision heading is independently trusted
   * @param hb 6-element row-major 2x3 bias Jacobian {@code [hb00, hb01, hb02, hb10, hb11, hb12]}
   * @param measR 3x3 vision measurement covariance
   * @param cfg active estimator configuration
   */
  void update(
      Slot slot,
      PoseHistory.Snapshot snap,
      Pose2d rawMeas,
      boolean hasClean3dHeading,
      double[] hb,
      double[] measR,
      SlipAwarePoseEstimator.Config cfg) {
    scratchBiasVec[0] = slot.bx;
    scratchBiasVec[1] = slot.by;
    scratchBiasVec[2] = slot.byaw;
    scratchRawRes[0] = rawMeas.getX() - snap.x;
    scratchRawRes[1] = rawMeas.getY() - snap.y;
    scratchRawRes[2] =
        hasClean3dHeading
            ? MathUtil.angleModulus(rawMeas.getRotation().getRadians() - snap.thetaRad)
            : 0.0;
    PoseFilterMath.updateCameraBiasState(
        scratchBiasVec,
        slot.P,
        scratchRawRes,
        hasClean3dHeading,
        hb,
        measR,
        snap.P,
        cfg.get(DoubleParam.CAMERA_OFFSET_LEARNING_GAIN),
        cfg.get(DoubleParam.CAMERA_MAX_OFFSET_M),
        cfg.get(DoubleParam.CAMERA_MAX_YAW_OFFSET_RAD),
        scratch);
    slot.bx = scratchBiasVec[0];
    slot.by = scratchBiasVec[1];
    slot.byaw = scratchBiasVec[2];
  }
}
