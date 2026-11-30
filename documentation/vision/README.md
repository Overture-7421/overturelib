# Vision

`OverVision` manages all AprilTag cameras on a robot in one subsystem and feeds their
measurements to a `SwerveChassis` (which fuses them with
[`SlipAwarePoseEstimator`](../pose-estimator/README.md)). Each entry in the camera list is a
`CameraConfig` naming the camera, its kind (`CameraKind.LIMELIGHT` or
`CameraKind.PHOTON_VISION`), and its `robotToCamera` transform.

[examples/Vision.java](examples/Vision.java) sets up Shelby's two Limelights and shows an
optional PhotonVision camera alongside them.

## Setting up `OverVision`

```java
Field tagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

OverVision.Defaults defaults = new OverVision.Defaults();
defaults.yawCorrectionThresholdDegrees = 10.0;

List<CameraConfig> cameras = List.of(
    new CameraConfig("limelight-left", CameraKind.LIMELIGHT, leftRobotToCamera)
        .withLimelightModel(LimelightModel.LL4),
    new CameraConfig("limelight-right", CameraKind.LIMELIGHT, rightRobotToCamera)
        .withLimelightModel(LimelightModel.LL4),
    new CameraConfig("camFront", CameraKind.PHOTON_VISION, frontRobotToCamera)
        .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE));

OverVision vision = new OverVision(tagLayout, chassis, defaults, cameras);
```

Notes on `CameraConfig`:

- **`robotToCamera` is required for every camera**, using WPILib's robot coordinate system
  (`+X` forward, `+Y` left, `+Z` up). Numbers used with the old `AprilTags`
  `cameraToRobotSupplier` copy over unchanged. For Limelights, `OverVision` converts the
  axes and pushes the pose down to the camera automatically, so code is the single source
  of truth.
- **Moving cameras (turrets, elevators)** pass a `Supplier<Transform3d>` instead of a fixed
  `Transform3d`. `OverVision` updates PhotonVision every loop and re-pushes the Limelight
  pose whenever the transform changes.
- **No manual standard-deviation arrays.** `SlipAwarePoseEstimator` computes directional
  range, cross-range, and heading uncertainty automatically from tag count, distance,
  ambiguity, and Limelight yaw latency. Use `.withTrustScale(...)` (or the live tunable at
  `/Tunables/Vision/<camera>/TrustScale`) if you want to trust one camera more (`> 1.0`) or
  less (`< 1.0`).
- **Heading trust.** Only frames solved from 2 or more AprilTags with independent 3D
  geometry (PhotonVision multi-tag or Limelight MegaTag1) can adjust heading. Single-tag
  frames and MegaTag2 frames adjust position only.
- **Enabling and disabling.** Call `vision.setEnabled(false)` to mute all cameras, or
  `vision.setCameraEnabled("limelight-left", false)` (also live at
  `/Tunables/Vision/<camera>/Enabled`) to mute one camera.

## Tuning the camera while the robot is disabled

While the robot is disabled, `OverVision` throttles every Limelight so it stays cool: it
processes one frame, then skips 200. The picture is the same, but it only updates every
few seconds, which makes exposure and brightness impossible to tune. At a competition the
robot is disabled whenever you get the chance to tune, so there is a switch.

**On the dashboard.** The library publishes a boolean at `/Vision/ThrottleWhenDisabled`.
In Elastic, drag that topic onto a tab and show it as a **Toggle Switch**. No robot code is
needed.

| Switch | Limelights while disabled |
| ------ | ------------------------- |
| On (the default) | Throttled, running cool |
| Off | Full rate, for tuning |

One switch covers every Limelight on the robot.

The switch stays where you leave it until the robot code restarts, so turn it back on
when you are done: an unthrottled camera runs hot while the robot waits in the queue.

## Telemetry and tunables

For each camera `<name>`, `OverVision` publishes:

- `/Vision/<name>/Pose` and `/Vision/<name>/TargetPoses` (logged and on NetworkTables,
  matching existing AdvantageScope layouts).
- `/Tunables/Vision/<name>/TrustScale` and `/Tunables/Vision/<name>/Enabled` (live knobs).
- `/Tunables/Vision/<name>/LearnedOffset/X`, `Y`, and `Yaw` (read-only mounting offsets
  learned by `SlipAwarePoseEstimator`, in robot meters and radians, so you can fold steady
  bracket offsets back into your `robotToCamera` transform).
