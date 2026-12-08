# OvertureLib Architecture Guide

A one-page map of how OvertureLib fits together so mentors can navigate, debug, and update the
library without memorizing the whole codebase.

See [GLOSSARY.md](../GLOSSARY.md) for the exact domain terms used in code and docs.

## How one 20 ms robot tick runs

Call `OvertureLoop.run()` once in `Robot.robotPeriodic()`. It enforces one fixed order so commands
take effect on the **same** 20 ms cycle (zero one-tick lag):

```text
Robot.robotPeriodic()
  └── OvertureLoop.run()
        ├── 1. Tunables / TunableRegistry update    (poll live dashboard knobs)
        ├── 2. CommandScheduler.run()
        │     ├── SwerveChassis.periodic()          (batched CAN read → odometry → observeSensors)
        │     ├── OverVision.periodic()             (poll Vision Cameras → feed Vision Observations)
        │     └── Scheduled commands execute        (setTargetSpeeds, SpeedModifiers, pivot, dodge)
        └── 3. Post-Flush Hooks
              └── SwerveChassis.flushOutputs()      (resolve intent → DrivetrainDynamics → Drivetrain I/O → Logging)
```

## Modules and hardware seams

Hardware vendor calls (CTRE Phoenix 6, PhotonVision, Limelight NT) sit behind small package-private
**seams** (dashed lines). Everything above a seam is plain Java tested in JUnit without Phoenix
desktop natives.

```text
Robot Code (Chassis, Vision, Robot)
  │
  ├── SwerveChassis (commands, intents, SpeedModifiers, telemetry)
  │     ├── SlipAwarePoseEstimator      (odometry + IMU slip + delayed Vision Observations)
  │     ├── HeadingController           (zero-tuning physics-derived heading control)
  │     ├── DrivetrainDynamics          (grip, battery budget, collisions, stall, anti-windup, setpoints)
  │     └── ┄┄┄ DrivetrainIO ┄┄┄        (production: PhoenixDrivetrainIO │ tests: fake)
  │               ├── OverPigeon ── ┄┄┄ PigeonIO ┄┄┄  (PhoenixPigeonIO │ fake)
  │               └── 4× SwerveModule ── ┄┄┄ SwerveModuleIO ┄┄┄  (PhoenixSwerveModuleIO │ fake)
  │
  ├── OverVision (multi-camera sorting, trust scales, tunables)
  │     └── ┄┄┄ VisionCamera ┄┄┄        (LimelightVisionCamera, PhotonVisionCamera │ fakes)
  │
  └── Logging ── ┄┄┄ LogSink ┄┄┄        (production: Phoenix SignalLogger │ tests: MockLogSink)
```

## Where to change what (mentor cheat sheet)

| If you want to… | Start here |
| --------------- | ---------- |
| Change CAN IDs, encoder offsets, or motor inversions | Robot's `Chassis.java` using `ModuleWiring` |
| Change wheel size, gear ratios, mass, COM, or current limits | Robot's `Chassis.java` using `SwerveChassisConfig.Builder` |
| Change default TalonFX drive/turn gains or motor config | `SwerveChassisConfig.resolveModule(...)` |
| Change wheel cosine scaling, turn deadband, or standstill 0 V brake | `SwerveModule.conditionCommand(...)` + `SwerveModuleTest` |
| Change traction, anti-tip, or battery-budget clamping | `DrivetrainDynamics` / `SwerveSetpointGenerator` + `DrivetrainDynamicsTest` |
| Change online carpet grip adaptation or battery sag model | `GripEstimator` / `BatteryBudget` + `OnlineEstimatorsTest` |
| Change heading lock or aim-at-point responsiveness | `HeadingController` + `HeadingControllerTest` |
| Change Matador Cut dodge feel or trigger | `SwerveDodge` + `SwerveDodgeTest` |
| Add/tune an AprilTag camera or change MegaTag1/2 settings | Robot's `Vision.java` using `CameraConfig.limelight(...)` / `CameraConfig.photon(...)` |
| Change camera pose conversion, throttling, or yaw watchdog | `LimelightVisionCamera` / `PhotonVisionCamera` + `OverVisionTest` |
| Change vision outlier gating or slip pose fusion | `SlipAwarePoseEstimator` (matrix math in `PoseFilterMath`, dashboard bindings in `SlipAwarePoseEstimatorTunables`) |
| Change Pigeon 2 mount-pose rotation or gravity subtraction | `OverPigeon` + `OverPigeonTest` |
| Bump WPILib / Phoenix 6 / PhotonLib versions | `build.gradle`, `vendordeps/*.json`, and `OvertureLib.json` |

## Making changes safely

1. **Run desktop tests first:** `./gradlew test` exercises swerve dynamics, module conditioning,
   pose estimation, vision, `OverPigeon`, `Logging`, and `OvertureLoop` in a few seconds with no
   robot required.
2. **Format before committing:** `./gradlew spotlessApply` applies Google Java Format.
3. **Keep Java sources pure ASCII:** Linux CI builds Javadoc strictly in UTF-8; avoid em-dashes
   or curly quotes inside `.java` files.
4. **Update examples if you change public methods:** Files under `documentation/*/examples/` are
   plain copy-paste robot templates and are not compiled by Gradle.
