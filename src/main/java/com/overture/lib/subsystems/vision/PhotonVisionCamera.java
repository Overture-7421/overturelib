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

  record TargetObservation(int fiducialId, Transform3d bestCameraToTarget, double poseAmbiguity) {}

  record SolvedFrame(
      Pose3d estimatedPose,
      double timestampSeconds,
      boolean isMultiTagCoproc,
      boolean isTrigSolve,
      List<TargetObservation> allTargets) {}

  interface Source {
    void setRobotToCameraTransform(Transform3d robotToCamera);

    void addHeadingData(double timestampSeconds, Rotation2d heading);

    void resetHeadingData(double timestampSeconds, Rotation2d heading);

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
      SolvedFrame solved = frames.get(i);
      if (solved.estimatedPose() == null) {
        clearTargets = true;
        continue;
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
            currentRobot3d.transformBy(ctx.robotToCamera()).transformBy(tgt.bestCameraToTarget()));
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
        clearTargets = true;
        continue;
      }

      avgDist /= numTags;
      Translation2d centroid = new Translation2d(sumX / numTags, sumY / numTags);
      boolean headingTrusted = solved.isMultiTagCoproc() && numTags >= 2;
      double ambiguity = (solved.isMultiTagCoproc() || solved.isTrigSolve()) ? 0.0 : maxAmbiguity;
      double yawLag = solved.isTrigSolve() ? kTrigSolveYawLatencySeconds : 0.0;
      out.add(
          new Observation(
              pose2d,
              solved.timestampSeconds(),
              numTags,
              avgDist,
              ambiguity,
              centroid,
              targetPoses.isEmpty() ? kEmptyPoses3d : targetPoses.toArray(Pose3d[]::new),
              headingTrusted,
              yawLag));
    }

    return new PollResult(out, Optional.empty(), clearTargets && out.isEmpty());
  }

  @Override
  public void resetHeadingData(double nowSeconds, Rotation2d heading) {
    source.resetHeadingData(nowSeconds, heading);
  }

  private static final class HardwarePhotonSource implements Source {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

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
