# Vision

`OverVision` manages all AprilTag cameras on a robot in one subsystem and feeds their
measurements to a `SwerveChassis` (which fuses them with
[`SlipAwarePoseEstimator`](../pose-estimator/README.md)). Each entry in the camera list is a
typed `CameraConfig` created via `CameraConfig.limelight(...)` or `CameraConfig.photon(...)`
with its coprocessor name and `robotToCamera` transform.

[examples/Vision.java](examples/Vision.java) sets up Shelby's two Limelights and shows an
optional PhotonVision camera alongside them.

## Setting up `OverVision`

```java
Field tagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

OverVision.Defaults defaults = new OverVision.Defaults();
defaults.yawCorrectionThresholdDegrees = 10.0;

List<CameraConfig> cameras = List.of(
    CameraConfig.limelight("limelight-left", leftRobotToCamera)
        .withModel(LimelightModel.LL4),
    CameraConfig.limelight("limelight-right", rightRobotToCamera)
        .withModel(LimelightModel.LL4),
    CameraConfig.photon("camFront", frontRobotToCamera)
        .withSingleTagStrategy(SingleTagStrategy.TRIG_SOLVE));

OverVision vision = new OverVision(tagLayout, chassis, defaults, cameras);
```

Notes on `CameraConfig`:

- **`robotToCamera` is required for every camera**, using WPILib's robot coordinate system
  (`+X` forward, `+Y` left, `+Z` up). For Limelights, `OverVision` converts the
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

## Configuration Options Reference

### `OverVision.Defaults` (shared defaults for all cameras)

| Field | Default | What it controls |
| ----- | ------- | ---------------- |
| `limelightMode` | `MEGA_TAG_2` | Default Limelight solve mode (`MEGA_TAG_1` or `MEGA_TAG_2`). |
| `limelightModel` | `LL3` | Default Limelight model (`LL3`, `LL3A`, `LL3G`, `LL4`) used to scale MegaTag2 spin yaw-lag uncertainty. |
| `imuAssistAlpha` | `0.005` | Limelight 4 Mode 4 internal IMU complementary filter gain. |
| `yawCorrectionThresholdDegrees` | `10.0` | MegaTag1 heading disagreement threshold before the yaw watchdog resets gyro heading. |
| `yawCorrectionMinTags` | `2` | Minimum visible tags required for a MegaTag1 yaw watchdog reset (keep `>= 2`). |
| `yawCorrectionMinStreak` | `5` | Consecutive disagreeing frames required before triggering a yaw reset. |
| `yawCorrectionMaxSpeedMetersPerSecond` | `1.5` | Maximum robot translation speed allowed during a yaw watchdog reset. |
| `singleTagStrategy` | `LOWEST_AMBIGUITY` | Default PhotonVision single-tag fallback (`LOWEST_AMBIGUITY` or `TRIG_SOLVE`). |
| `trustScale` | `1.0` | Global initial trust multiplier inherited by cameras without an override. |

### `CameraConfig.Limelight` Overrides

- `.withModel(LimelightModel)` — set `LL3`, `LL3A`, `LL3G`, or `LL4` so spin uncertainty matches
  your hardware's real yaw latency.
- `.withMode(LimelightMode)` — override `MEGA_TAG_1` vs. `MEGA_TAG_2` on one camera.
- `.withAlliancePipelines(blueIndex, redIndex)` — switches Limelight pipelines automatically when
  Driver Station alliance changes (no `LimelightHelpers` calls needed).
- `.withImuAssistAlpha(alpha)`, `.withYawCorrectionThresholdDegrees(deg)`,
  `.withYawCorrectionMinTags(n)`, `.withYawCorrectionMinStreak(n)`,
  `.withYawCorrectionMaxSpeedMetersPerSecond(mps)` — per-camera watchdog/IMU overrides.
- `.withTrustScale(scale)` and `.withEnabled(boolean)` — initial camera weight and mute state.

### `CameraConfig.Photon` Overrides

- `.withSingleTagStrategy(SingleTagStrategy)` — `LOWEST_AMBIGUITY` or gyro-assisted `TRIG_SOLVE`.
- `.withTrustScale(scale)` and `.withEnabled(boolean)` — initial camera weight and mute state.

## Telemetry and tunables

For each camera `<name>`, `OverVision` publishes:

- `/Vision/<name>/Pose` and `/Vision/<name>/TargetPoses` (logged and on NetworkTables,
  matching existing AdvantageScope layouts).
- `/Tunables/Vision/<name>/TrustScale` and `/Tunables/Vision/<name>/Enabled` (live knobs).
- `/Tunables/Vision/<name>/LearnedOffset/X`, `Y`, and `Yaw` (read-only mounting offsets
  learned by `SlipAwarePoseEstimator`, in robot meters and radians, so you can fold steady
  bracket offsets back into your `robotToCamera` transform).
