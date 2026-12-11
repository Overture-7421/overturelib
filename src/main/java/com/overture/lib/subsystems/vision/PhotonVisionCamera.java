// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** PhotonVision adapter for {@link VisionCamera} owning heading history and pose solving. */
final class PhotonVisionCamera implements VisionCamera {
  private static final double kTrigSolveYawLatencySeconds = 0.025;
  private static final Pose3d[] kEmptyPoses3d = new Pose3d[0];

  /** Single AprilTag observation extracted from a PhotonVision pipeline result. */
  record TargetObservation(int fiducialId, Transform3d bestCameraToTarget, double poseAmbiguity) {}

  /** Solved PhotonVision robot pose frame with solve mode and raw target list. */
  record SolvedFrame(
      Pose3d estimatedPose,
      double timestampSeconds,
      boolean isMultiTagCoproc,
      boolean isTrigSolve,
      List<TargetObservation> allTargets) {}

  /** Hardware/test seam for polling unread frames from one PhotonVision camera. */
  interface Source {
    /** Updates the camera's 3D robot-to-camera mounting transform. */
    void setRobotToCameraTransform(Transform3d robotToCamera);

    /** Feeds current gyro heading into the pose estimator's heading buffer for trig solves. */
    void addHeadingData(double timestampSeconds, Rotation2d heading);

    /** Clears and re-seeds the heading history buffer after a chassis heading reset. */
    void resetHeadingData(double timestampSeconds, Rotation2d heading);

    /** Drains and solves all unread PhotonVision frames using {@code singleTagStrategy}. */
    List<SolvedFrame> pollUnreadFrames(SingleTagStrategy singleTagStrategy);
  }

  private final AprilTagFieldLayout tagLayout;
  private final Source source;
  private final SingleTagStrategy singleTagStrategy;

  /**
   * Builds a {@link PhotonVisionCamera} from typed config and shared defaults, substituting a fake
   * {@link Source} in unit tests when non-null.
   */
  static PhotonVisionCamera fromConfig(
      CameraConfig.Photon cfg,
      OverVision.Defaults defaults,
      AprilTagFieldLayout tagLayout,
      Transform3d initialRobotToCamera,
      Source source) {
    SingleTagStrategy strategy =
        cfg.getSingleTagStrategy() != null
            ? cfg.getSingleTagStrategy()
            : defaults.singleTagStrategy;
    return new PhotonVisionCamera(cfg.getName(), tagLayout, strategy, initialRobotToCamera, source);
  }

  /** Constructs a PhotonVision camera adapter backed by real hardware or a test {@link Source}. */
  PhotonVisionCamera(
      String cameraName,
      AprilTagFieldLayout tagLayout,
      SingleTagStrategy singleTagStrategy,
      Transform3d initialRobotToCamera,
      Source source) {
    this.tagLayout = Objects.requireNonNull(tagLayout, "tagLayout");
    this.singleTagStrategy = Objects.requireNonNull(singleTagStrategy, "singleTagStrategy");
    this.source =
        source != null
            ? source
            : new HardwarePhotonSource(
                Objects.requireNonNull(cameraName),
                tagLayout,
                Objects.requireNonNull(initialRobotToCamera, "initialRobotToCamera"));
  }

  @Override
  public PollResult poll(Context ctx) {
    source.setRobotToCameraTransform(ctx.robotToCamera());
    source.addHeadingData(ctx.nowSeconds(), ctx.estimatedPose().getRotation());

    List<SolvedFrame> frames = source.pollUnreadFrames(singleTagStrategy);
    if (frames.isEmpty()) {
      return PollResult.EMPTY;
    }

    List<Observation> out = new ArrayList<>(frames.size());
    boolean clearTargets = false;
    Pose3d currentRobot3d = new Pose3d(ctx.estimatedPose());
    for (int i = 0; i < frames.size(); i++) {
      Observation obs = convertSolvedFrame(frames.get(i), currentRobot3d, ctx.robotToCamera());
      if (obs == null) {
        clearTargets = true;
      } else {
        out.add(obs);
      }
    }
    return new PollResult(out, Optional.empty(), clearTargets && out.isEmpty());
  }

  /**
   * Converts one PhotonVision {@link SolvedFrame} into a normalized {@link Observation}, or null.
   */
  private Observation convertSolvedFrame(
      SolvedFrame solved, Pose3d currentRobot3d, Transform3d robotToCamera) {
    if (solved.estimatedPose() == null) {
      return null;
    }
    Pose2d pose2d = solved.estimatedPose().toPose2d();
    List<TargetObservation> targets = solved.allTargets();
    int numTags = 0;
    double avgDist = 0.0;
    double sumX = 0.0;
    double sumY = 0.0;
    double maxAmbiguity = 0.0;
    List<Pose3d> targetPoses = new ArrayList<>(targets.size());

    for (int t = 0; t < targets.size(); t++) {
      TargetObservation tgt = targets.get(t);
      targetPoses.add(
          currentRobot3d.transformBy(robotToCamera).transformBy(tgt.bestCameraToTarget()));
      if (Double.isFinite(tgt.poseAmbiguity()) && tgt.poseAmbiguity() > maxAmbiguity) {
        maxAmbiguity = tgt.poseAmbiguity();
      }
      Optional<Pose3d> tagPoseOpt = tagLayout.getTagPose(tgt.fiducialId());
      if (tagPoseOpt.isPresent()) {
        Pose3d tagPose = tagPoseOpt.get();
        numTags++;
        avgDist += tagPose.toPose2d().getTranslation().getDistance(pose2d.getTranslation());
        sumX += tagPose.getX();
        sumY += tagPose.getY();
      }
    }
    if (numTags <= 0) {
      return null;
    }
    return buildObservation(
        solved, pose2d, numTags, avgDist, sumX, sumY, maxAmbiguity, targetPoses);
  }

  /** Finalizes centroid, ambiguity, and heading-trust metadata for a valid PhotonVision frame. */
  private static Observation buildObservation(
      SolvedFrame solved,
      Pose2d pose2d,
      int numTags,
      double distSum,
      double sumX,
      double sumY,
      double maxAmbiguity,
      List<Pose3d> targetPoses) {
    Translation2d centroid = new Translation2d(sumX / numTags, sumY / numTags);
    boolean headingTrusted = solved.isMultiTagCoproc() && numTags >= 2;
    double ambiguity = (solved.isMultiTagCoproc() || solved.isTrigSolve()) ? 0.0 : maxAmbiguity;
    double yawLag = solved.isTrigSolve() ? kTrigSolveYawLatencySeconds : 0.0;
    return new Observation(
        pose2d,
        solved.timestampSeconds(),
        numTags,
        distSum / numTags,
        ambiguity,
        centroid,
        targetPoses.isEmpty() ? kEmptyPoses3d : targetPoses.toArray(Pose3d[]::new),
        headingTrusted,
        yawLag);
  }

  @Override
  public void resetHeadingData(double nowSeconds, Rotation2d heading) {
    source.resetHeadingData(nowSeconds, heading);
  }

  /** Production {@link Source} backed by {@link PhotonCamera} and {@link PhotonPoseEstimator}. */
  private static final class HardwarePhotonSource implements Source {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

    /** Constructs a PhotonLib hardware source wrapping {@link PhotonCamera} and pose estimator. */
    HardwarePhotonSource(
        String cameraName, AprilTagFieldLayout tagLayout, Transform3d initialRobotToCamera) {
      this.camera = new PhotonCamera(cameraName);
      this.poseEstimator = new PhotonPoseEstimator(tagLayout, initialRobotToCamera);
    }

    @Override
    public void setRobotToCameraTransform(Transform3d robotToCamera) {
      poseEstimator.setRobotToCameraTransform(robotToCamera);
    }

    @Override
    public void addHeadingData(double timestampSeconds, Rotation2d heading) {
      poseEstimator.addHeadingData(timestampSeconds, heading);
    }

    @Override
    public void resetHeadingData(double timestampSeconds, Rotation2d heading) {
      poseEstimator.resetHeadingData(timestampSeconds, heading);
    }

    @Override
    public List<SolvedFrame> pollUnreadFrames(SingleTagStrategy singleTagStrategy) {
      List<PhotonPipelineResult> unread = camera.getAllUnreadResults();
      if (unread.isEmpty()) {
        return List.of();
      }
      List<SolvedFrame> out = new ArrayList<>(unread.size());
      for (PhotonPipelineResult result : unread) {
        Optional<EstimatedRobotPose> visionEst = poseEstimator.estimateCoprocMultiTagPose(result);
        if (visionEst.isEmpty()) {
          visionEst =
              singleTagStrategy == SingleTagStrategy.TRIG_SOLVE
                  ? poseEstimator.estimatePnpDistanceTrigSolvePose(result)
                  : poseEstimator.estimateLowestAmbiguityPose(result);
        }
        if (visionEst.isEmpty()) {
          out.add(new SolvedFrame(null, result.getTimestampSeconds(), false, false, List.of()));
          continue;
        }
        EstimatedRobotPose solved = visionEst.get();
        List<PhotonTrackedTarget> rawTargets = result.getTargets();
        List<TargetObservation> targets = new ArrayList<>(rawTargets.size());
        for (PhotonTrackedTarget t : rawTargets) {
          targets.add(
              new TargetObservation(
                  t.getFiducialId(), t.getBestCameraToTarget(), t.getPoseAmbiguity()));
        }
        out.add(
            new SolvedFrame(
                solved.estimatedPose,
                solved.timestampSeconds,
                solved.strategy == PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                solved.strategy == PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                targets));
      }
      return out;
    }
  }
}
