# `SlipAwarePoseEstimator`

`SlipAwarePoseEstimator` is OvertureLib's field-position tracker for swerve drivetrains. It
replaces WPILib's default `SwerveDrivePoseEstimator` inside `SwerveChassis` and works hand in
hand with [`OverVision`](../vision/README.md).

This guide explains what the estimator does in plain English — no matrix algebra needed —
along with how to read its logs and tune it on a real robot.

> **Important note on default numbers:** Every default threshold and noise number in
> `SlipAwarePoseEstimator.Config` was tuned in physics simulations (wheel slip, defense hits,
> camera delay, and slightly bent camera brackets), **not yet on carpet**. Review logs on a
> practice field before relying on them in a match.

## Quick glossary (terms explained before we use them)

- **Odometry:** Estimating where the robot moved by counting wheel rotations and reading the
  gyroscope angle. Fast and smooth, but drifts whenever wheels slip or another robot pushes
  you.
- **IMU (Inertial Measurement Unit):** The motion sensor chip on the robot (such as a CTRE
  Pigeon 2) containing both a **gyroscope** (measures turning) and an **accelerometer**
  (measures shoves and acceleration).
- **PnP (Perspective-n-Point):** The camera geometry math that figures out where a camera is
  from the corners of one or more AprilTags in its image.
- **MegaTag1 vs. MegaTag2:** Limelight's two AprilTag modes. **MegaTag1** solves both
  position and heading from tag corners alone (great with 2+ tags, jumpy on 1 distant tag).
  **MegaTag2** locks in the robot's gyro heading to get a much steadier single-tag position,
  at the cost of trusting whatever heading we sent the camera.
- **Uncertainty (1-sigma / standard deviation):** The estimator's own "error bar" (in meters
  or radians) for how sure it is about where the robot is right now. Bigger uncertainty means
  "doubt the wheels, listen to the cameras."

## What it does differently from WPILib's default estimator

1. **Catches wheel slip and collisions with the IMU.**
   Every loop, the estimator compares how hard the wheels *claim* the robot accelerated
   against what the Pigeon 2's gravity-compensated accelerometer *actually felt*. During
   normal grip driving they agree, so the estimator trusts the smooth wheel encoders. When
   wheels spin on carpet, lock up, or another robot slams into you, the two disagree sharply:
   the estimator immediately widens its position error bar along the direction of the slip so
   the very next AprilTag frame snaps the pose back onto the field instead of fighting
   stubborn wheel history for several seconds.
2. **Shapes camera trust by direction (range vs. side-to-side).**
   Cameras judge left/right angle to an AprilTag much more accurately than depth (distance
   away). Instead of treating every camera reading as a round circle of error, the estimator
   stretches its error bar along each camera's line of sight to the tags. Two cameras viewing
   tags from different angles cross-check each other's weak depth axis automatically.
3. **Accounts for spinning MegaTag2 yaw lag.**
   When the robot spins fast, a Limelight's MegaTag2 pose uses a robot heading that is a few
   milliseconds old (~15 ms over NetworkTables on a Limelight 3/3G, ~3 ms on a Limelight 4's
   internal IMU). The estimator widens side-to-side uncertainty proportionally to
   `distance * turnRate * yawLag` so fast spins do not tug the position sideways.
4. **Replays out-of-order camera frames without erasing newer ones.**
   If a slower PhotonVision frame from 90 ms ago arrives *after* a faster Limelight frame
   from 30 ms ago, WPILib's default estimator rewinds to 90 ms and throws the 30 ms update
   away. `SlipAwarePoseEstimator` inserts the older frame into its 1.5-second history and
   re-applies every newer wheel step and camera frame on top of it.
5. **Rejects bad frames, yet recovers after a heavy crash.**
   Wild single-frame camera glitches (such as an ambiguous single-tag flip) are rejected or
   softened before they can yank the robot pose. However, if **3 clean frames in a row** all
   insist the robot is in a new spot (for example, after being shoved across the field out of
   camera view), the estimator widens its uncertainty and relocalizes immediately.
6. **Learns small camera mounting errors per camera (including 3+ cameras).**
   A bracket bent by 2 degrees or measured 3 cm off pulls a normal estimator back and forth
   as different cameras see tags. When the robot is well localized and moving gently,
   `SlipAwarePoseEstimator` learns each camera's individual `(X, Y, Yaw)` mounting offset
   (clamped to `+/-9 cm` and `+/-0.08 rad`) and subtracts it automatically. With 3 or more
   cameras, each camera gets its own independent offset slot, and multiple viewing angles make
   a single bent mount stand out even more clearly.

## Reading the logs in AdvantageScope

| Topic | Where | What to look for |
| ----- | ----- | ---------------- |
| `/Swerve/Chassis/Pose` | Dashboard + Log | Final fused robot pose used by driving and auto paths |
| `/Swerve/Chassis/PoseEstimator/Slipping` | Dashboard + Log | Turns `true` during wheel spin, hard braking, or defense hits |
| `/Swerve/Chassis/PoseEstimator/SlipMagnitude` | Log | Filtered IMU-vs-wheel disagreement (`m/s^2`). Compare carpet seams vs real skids here to tune `Slip/ReactionThreshold` |
| `/Swerve/Chassis/PoseEstimator/PositionStdDev` | Dashboard + Log | 1-sigma position error bar (`m`). Grows while driving blind or slipping; shrinks when tags are visible |
| `/Swerve/Chassis/PoseEstimator/HeadingStdDev` | Dashboard + Log | 1-sigma heading error bar (`rad`) |
| `/Swerve/Chassis/PoseEstimator/AcceptedVisionFrames` | Log | Should climb steadily whenever any camera sees AprilTags |
| `/Swerve/Chassis/PoseEstimator/RejectedVisionFrames` | Log | Occasional bumps are normal outlier rejections; rapid climbing means camera poses or field layout do not match reality |

## Live `/Tunables` reference

`SwerveChassis` publishes the estimator at
`/Tunables/Swerve/Chassis/PoseEstimator/`, and `OverVision` publishes per-camera controls at
`/Tunables/Vision/<cameraName>/`.

- **No persistence across reboots:** Every boot starts from the `Config` in robot code. Copy
  any tuned numbers you want to keep into `SlipAwarePoseEstimator.Config.builder()` or
  `CameraConfig`:

  ```java
  SlipAwarePoseEstimator.Config estConfig =
      SlipAwarePoseEstimator.Config.builder()
          .set(PoseEstimatorParam.DoubleParam.SLIP_REACTION_THRESHOLD_MPS2, 6.0)
          .set(PoseEstimatorParam.DoubleParam.VISION_TRUST_SCALE, 1.2)
          .build();
  ```
- **Safe setters:** Values are clamped to safe ranges (and cross-field invariants like
  `TiltMaxDeg >= TiltStartDeg + 1.0` are enforced live) and `NaN` / infinity is ignored.
  **Leave `/Tunables` untouched during an official match.**
- **Layout:** The 12 everyday **Core** knobs sit directly under `<Group>/<Name>`; deeper filter
  parameters sit under `Advanced/<Group>/<Name>`.

### Estimator knobs (`/Tunables/Swerve/Chassis/PoseEstimator/...`)

| Path | Unit | Default | Safe range | What it controls |
| ---- | ---- | ------- | ---------- | ---------------- |
| `Odometry/PositionNoise` *(Core)* | `m` / loop | `0.003` | `0 - 0.05` | Baseline wheel position drift added each loop |
| `Odometry/DistanceNoise` *(Core)* | fraction | `0.022` | `0 - 0.2` | Extra wheel position uncertainty per meter driven |
| `Advanced/Odometry/HeadingNoise` | `rad` / loop | `0.0004` | `0 - 0.02` | Baseline gyro drift per loop |
| `Advanced/Odometry/TurnNoise` | fraction | `0.004` | `0 - 0.1` | Extra gyro uncertainty per radian turned |
| `Advanced/Odometry/TiltStartDeg` | `deg` | `4.0` | `0.5 - 20` | Robot tilt (climbing a ramp or bump) where wheel distance starts being trusted less |
| `Advanced/Odometry/TiltMaxDeg` | `deg` | `25.0` | `start+1 - 60` | Steep tilt where wheel distance is ignored because wheels are off-flat or airborne |
| `Advanced/Odometry/TiltNoiseMultiplier` | multiplier | `4.0` | `1 - 20` | How much wider the wheel error bar gets at maximum tilt |
| `Advanced/Odometry/DisabledNoiseMultiplier` | multiplier | `5.0` | `1 - 25` | How much wider the wheel error bar gets while disabled (so cameras snap pose quickly before auto) |
| `Slip/ReactionThreshold` *(Core)* | `m/s^2` | `5.5` | `0.5 - 15` | How much the accelerometer and wheels must disagree before `Slipping` turns on. Raise this if carpet bumps trigger false slip |
| `Slip/AlongSlipGain` *(Core)* | multiplier | `1.4` | `0 - 5` | How much wider the error bar stretches in the direction the robot slid |
| `Advanced/Slip/KinematicThreshold` | `m/s` | `0.45` | `0.05 - 5` | Speed disagreement among the 4 wheels that flags one or more tires spinning out |
| `Advanced/Slip/GyroOmegaThreshold` | `rad/s` | `0.75` | `0.1 - 10` | Turn-rate disagreement between wheels and gyro that flags rotational slip |
| `Advanced/Slip/FilterSmoothing` | `0 - 0.95` | `0.72` | `0 - 0.95` | Smoothing on the slip signal (higher = smoother, slower to react to brief bumps) |
| `Advanced/Slip/IsotropicNoise` | `m / (m/s^2)` | `0.012` | `0 - 0.2` | Extra all-direction position error bar added during slip |
| `Advanced/Slip/HeadingNoise` | `rad / (m/s^2)` | `0.0015` | `0 - 0.05` | Extra heading error bar added during hard collisions |
| `ImuBlend/Enabled` *(Core)* | boolean | `false` | - | Uses accelerometer speed to help bridge wheelspin. Keep `false` on bumpy fields unless tested |
| `Advanced/ImuBlend/Threshold` | `m/s^2` | `3.0` | `0.5 - 10` | Disagreement level where accelerometer speed blending begins |
| `Advanced/ImuBlend/WheelTrustFalloff` | multiplier | `0.85` | `0 - 5` | How fast wheel trust drops once slip passes the threshold |
| `Advanced/ImuBlend/MinWheelTrust` | `0 - 1` | `0.12` | `0 - 1` | Minimum weight kept on wheel speed during heavy wheelspin |
| `Advanced/ImuBlend/MaxWheelTrust` | `0 - 1` | `0.90` | `0 - 1` | Maximum weight kept on wheel speed once blending activates |
| `Vision/TrustScale` *(Core)* | multiplier | `1.0` | `0.1 - 10` | Global camera trust (`> 1` trusts all cameras more; `< 1` trusts them less) |
| `Vision/MaxSingleTagDistance` *(Core)* | `m` (`0`=off) | `0.0` | `0 - 20` | Optional max distance to accept 1-tag frames (`0` lets error bars and outlier gates decide) |
| `Advanced/Vision/RangeNoiseBase` | `m` | `0.025` | `0 - 1` | Close-up depth error bar (along the camera's line of sight) |
| `Advanced/Vision/RangeNoisePerM2` | `m / m^2` | `0.015` | `0 - 1` | How fast depth error grows as tags get farther away |
| `Advanced/Vision/CrossNoiseBase` | `m` | `0.018` | `0 - 1` | Close-up side-to-side error bar (left/right across the camera view) |
| `Advanced/Vision/CrossNoisePerM2` | `m / m^2` | `0.009` | `0 - 1` | How fast side-to-side error grows as tags get farther away |
| `Advanced/Vision/HeadingNoiseBase` | `rad` | `0.08` | `0 - 1` | Close-up heading error bar on 2+ tag frames |
| `Advanced/Vision/HeadingNoisePerM2` | `rad / m^2` | `0.025` | `0 - 1` | How fast 2+ tag heading error grows with distance |
| `Advanced/Vision/MinDistance` | `m` | `0.4` | `0.1 - 2` | Minimum tag distance used in error formulas (prevents over-trusting super-close tags) |
| `Gates/MaxMahalanobisSq` *(Core)* | score | `22.0` | `5 - 100` | Statistical outlier cutoff (*Mahalanobis distance squared*): ignores frames that are wildly impossible given our current error bar |
| `Gates/PositionGateMin` *(Core)* | `m` | `0.70` | `0.1 - 5` | Minimum jump distance allowed before a frame is blocked as a sudden teleport |
| `Advanced/Gates/SoftMahalanobisSq` | score | `3.24` | `1 - 22` | Score where suspicious frames start being trusted less instead of rejected outright |
| `Advanced/Gates/SoftInflation` | multiplier | `0.85` | `0 - 5` | How strongly suspicious frames are down-weighted |
| `Advanced/Gates/PositionGateSigmas` | sigmas | `4.5` | `1 - 10` | How many error bars away a camera pose can jump before being rejected |
| `Advanced/Gates/PositionGateMargin` | `m` | `0.35` | `0 - 2` | Extra meter buffer added to the jump cutoff |
| `Advanced/Gates/RecoveryRejects` | frames | `3` | `1 - 10` | Clean frames in a row needed to snap to a new position after a big shove |
| `Advanced/Gates/RecoveryMaxAmbiguity` | `0 - 1` | `0.25` | `0 - 1` | Maximum tag ambiguity allowed to count toward crash recovery (lower = cleaner image) |
| `CameraOffsets/Learn` *(Core)* | boolean | `true` | - | Turn `false` to freeze all learned camera mounting offsets |
| `CameraOffsets/Apply` *(Core)* | boolean | `true` | - | Turn `false` to stop subtracting learned camera offsets |
| `CameraOffsets/Reset` *(Core)* | button | `false` | - | Toggle `true` to zero all learned camera offsets immediately |
| `Advanced/CameraOffsets/LearningGain` | `0 - 1` | `0.25` | `0 - 1` | How fast camera mounting offsets adapt |
| `Advanced/CameraOffsets/MaxOffset` | `m` | `0.09` | `0 - 0.3` | Maximum X/Y bracket error the estimator will auto-correct (`+/-9 cm` default) |
| `Advanced/CameraOffsets/MaxYawOffset` | `rad` | `0.08` | `0 - 0.3` | Maximum angle bracket error the estimator will auto-correct (`+/-4.6 deg` default) |
| `Advanced/CameraOffsets/MaxPositionVariance` | `m^2` | `0.012` | `0.001 - 0.1` | Robot pose must be at least this confident before learning camera bracket offsets |
| `Advanced/CameraOffsets/MaxMahalanobisSq` | score | `4.5` | `0.5 - 22` | How closely a frame must agree with the robot pose to count toward learning camera offsets |
| `Advanced/CameraOffsets/MaxAmbiguity` | `0 - 1` | `0.22` | `0 - 1` | Maximum tag ambiguity allowed when learning camera offsets (lower = cleaner image) |
| `Advanced/CameraOffsets/MaxTurnRate` | `rad/s` | `1.5` | `0.1 - 10` | Fastest spin rate allowed when learning camera offsets (avoids motion blur) |

### Read-only estimator state (`/Tunables/Swerve/Chassis/PoseEstimator/State/...`)

- `State/SlipMagnitude` (`m/s^2`), `State/Slipping` (`boolean`), `State/PositionStdDev` (`m`),
  and `State/HeadingStdDev` (`rad`).

### Per-camera controls (`/Tunables/Vision/<cameraName>/...`)

- `TrustScale` (`0.1 - 10.0`, live), `Enabled` (`boolean`, live), and read-only
  `LearnedOffset/X` (`m`), `LearnedOffset/Y` (`m`), `LearnedOffset/Yaw` (`rad`).
