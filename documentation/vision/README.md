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
AprilTagFieldLayout tagLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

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
- **No hand-tuned standard-deviation arrays.** Cameras are naturally better at judging left/right
  angle to an AprilTag than depth (distance away). `SlipAwarePoseEstimator` computes that
  directional error bar automatically from tag count, distance, image ambiguity, and camera delay.
  If one camera is shakier or less accurate than another, just adjust `.withTrustScale(...)` (or
  `/Tunables/Vision/<camera>/TrustScale` — `> 1.0` trusts it more, `< 1.0` trusts it less).
- **Heading trust.** Only frames seeing **2 or more AprilTags** (PhotonVision multi-tag or
  Limelight MegaTag1) can correct robot heading. Single-tag frames and MegaTag2 frames correct X/Y
  position only, so a noisy single tag can never spin your heading.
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
| `limelightMode` | `MEGA_TAG_2` | Default Limelight mode: `MEGA_TAG_2` uses your gyro heading for steadier single-tag position; `MEGA_TAG_1` solves position and heading from tag corners alone. |
| `limelightModel` | `LL3` | Your Limelight hardware (`LL3`, `LL3A`, `LL3G`, `LL4`). Tells the estimator how much heading delay the camera has while the robot spins fast. |
| `imuAssistAlpha` | `0.005` | On Limelight 4 (Mode 4), controls how fast the camera's built-in gyro blends toward your robot's Pigeon 2 heading. |
| `yawCorrectionThresholdDegrees` | `10.0` | **Yaw watchdog:** if a multi-tag camera disagrees with your gyro by more than this many degrees while driving slowly, it resets your gyro heading to match the field. |
| `yawCorrectionMinTags` | `2` | Minimum tags visible before the yaw watchdog is allowed to reset gyro heading (keep `>= 2` so a single-tag glitch never resets your gyro). |
| `yawCorrectionMinStreak` | `5` | How many frames in a row must disagree before resetting the gyro (ignores one-frame blips). |
| `yawCorrectionMaxSpeedMetersPerSecond` | `1.5` | Maximum robot driving speed allowed during a gyro reset (keeps motion blur from causing bad resets). |
| `singleTagStrategy` | `LOWEST_AMBIGUITY` | How PhotonVision handles seeing only 1 tag: `LOWEST_AMBIGUITY` picks the best camera-only guess; `TRIG_SOLVE` uses your gyro angle + trigonometry for a steadier distance. |
| `trustScale` | `1.0` | Starting trust multiplier for all cameras (`> 1.0` = trust more, `< 1.0` = trust less). |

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
