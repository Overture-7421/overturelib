# OvertureLib Architecture Guide

A one-page map of how OvertureLib fits together so mentors can navigate, debug, and update the
library without memorizing the whole codebase.

See [GLOSSARY.md](../GLOSSARY.md) for the exact domain terms used in code and docs.

## How one 20 ms robot tick runs

Extend `OverRobot` instead of `TimedRobot` (or call `OvertureLoop.run()` manually in
`Robot.robotPeriodic()`). `OverRobot.robotPeriodic()` is `final` and runs `OvertureLoop` in one
fixed order so commands take effect on the **same** 20 ms cycle (zero one-tick lag):

```text
OverRobot.robotPeriodic()
  ├── beforeLoop()                                  (optional pre-loop hook)
  ├── OvertureLoop.executeCycle()
  │     ├── 1. Tunables / TunableRegistry update    (poll live dashboard knobs)
  │     ├── 2. CommandScheduler.run()
  │     │     ├── SwerveChassis.periodic()          (batched CAN read → odometry → observeSensors)
  │     │     ├── OverVision.periodic()             (poll Vision Cameras → feed Vision Observations)
  │     │     └── Scheduled commands execute        (setTargetSpeeds, SpeedModifiers, pivot, dodge)
  │     └── 3. Post-Flush Hooks
  │           └── SwerveChassis.flushOutputs()      (resolve intent → DrivetrainDynamics → Drivetrain I/O → Logging)
  └── afterLoop()                                   (optional post-flush telemetry/dashboard hook)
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
  ├── Default Mechanisms (Elevator, Arm, Turret ── extends PositionalMechanism; Flywheel, Roller ── extends BaseMechanism)
  │     ├── ┄┄┄ MechanismIO ┄┄┄         (production: PhoenixMechanismIO │ tests: InMemoryMechanismIO)
  │     └── ┄┄┄ DualEncoderIO ┄┄┄       (production: PhoenixDualEncoderIO │ tests: InMemoryDualEncoderIO)
  │
  ├── Shared Subsystem Policies (`com.overture.lib.subsystems`: CoastPolicy, CoastRequest, NeutralMode)
  ├── Energy (`com.overture.lib.energy`: EnergyBudget, SupplyCurrentPolicy, BreakerModel)
  ├── Logging ── ┄┄┄ LogSink ┄┄┄        (production: Phoenix SignalLogger │ tests: MockLogSink)
  └── HardwareConfigQueue ── ┄┄┄ Executor ┄┄┄  (single serialized CAN-config daemon │ tests: sync)
```

## Where to change what (mentor cheat sheet)

| If you want to… | Start here |
| --------------- | ---------- |
| Change CAN IDs, encoder offsets, or motor inversions | Robot's `Chassis.java` using `ModuleWiring` |
| Change wheel size, gear ratios, mass, COM, or current limits | Robot's `Chassis.java` using `SwerveChassisConfig.Builder` |
| Change default TalonFX drive/turn gains or Phoenix translation | `SwerveChassisConfig`, `PhoenixSwerveConfigTranslator` (`docs/adr/0002-vendor-free-configs-with-phoenix-escape-hatches.md`) |
| Change wheel cosine scaling, turn deadband, coupling, or standstill 0 V brake | `SwerveModule.conditionCommand(...)` + `DriveSteerCouplingMath` |
| Change high-rate odometry sampling (200/250 Hz) or sample timestamps | `OdometrySampler`, `OdometryQueue`, `ChassisControlLoop`, `SampleTimeMath` |
| Change 100 Hz inner swerve control loop or `followHighRate` handoff | `ChassisControlLoop`, `ChassisIntentBuffer`, `ChassisMatchPolicy`, `HighRateChassisController` |
| Change traction, anti-tip, force feedforward, or battery-budget clamping | `DrivetrainDynamics`, `SwerveSetpointGenerator`, `ModuleCommandResolver`, `ChassisForceMath` |
| Change main-breaker thermal model or whole-robot priority current allocation | `com.overture.lib.energy` (`BreakerModel`, `EnergyBudget`, `SupplyCurrentPolicy`, `BreakerThermalMath`, `CurrentBudgetMath`) |
| Build or customize competition elevators, arms/hoods, turrets, flywheels, or rollers | `com.overture.lib.subsystems.mechanisms` (`BaseMechanism`, `PositionalMechanism`, `ElevatorMechanism`, `ArmMechanism`, `TurretMechanism`, `FlywheelMechanism`, `RollerMechanism`) |
| Change dual-encoder CRT turret solving, turret wrap hysteresis, or mechanism unit math | `DualEncoderMath`, `TurretMath`, `MechanismMath` |
| Change serialized async CAN config writes across drivetrain and mechanisms | `HardwareConfigQueue` (`docs/adr/0001-single-serialized-hardware-config-queue.md`) |
| Change online carpet grip adaptation or battery sag model | `GripEstimator` / `BatteryBudget` + `OnlineEstimatorsTest` |
| Change heading lock or aim-at-point responsiveness | `HeadingController` + `HeadingControlMath` + `AimMath` |
| Change `driveToPose`, built-in yaw-rate damping, or `corridorAssist` | `DriveToPoseCommand`/`PoseProfileMath`, `YawRateDamper`/`YawRateDampingMath`, `CorridorAssistCommand`/`CorridorMath` |
| Change shoot-on-the-move virtual target or miss-radius readiness | `ShotSolver`, `ShotSolution`, `MovingTargetMath`, `AimRateMath`, `AimAtMovingTargetCommand` |
| Change disabled auto-coast policy or starting-line pose alert | `com.overture.lib.subsystems.CoastPolicy`, `StandstillMath`, `StartPoseAlert`/`PoseToleranceMath` |
| Change wheel-radius characterization, steer SysId, or deterministic replay | `WheelRadiusCharacterizationCommand`/`WheelRadiusMath`, `ChassisCommands`, `InputRecorder`/`ReplayDrivetrainIO` |
| Change Matador Cut dodge feel or trigger | `SwerveDodge` + `DodgeMath` + `SwerveDodgeTest` |
| Add/tune an AprilTag camera, target status, or alliance pipelines | Robot's `Vision.java` using `CameraConfig.limelight(...)`, `OverVision`, `AlliancePipelineSelector` |
| Change camera pose conversion, throttling, or yaw watchdog | `LimelightVisionCamera` / `PhotonVisionCamera` + `OverVisionTest` |
| Change vision outlier gating, tilt scaling, or slip pose fusion | `SlipAwarePoseEstimator` (`PoseEstimatorParam`, `PoseFilterMath`, `SlipMath`, `TiltMath`, `VisionGateMath`, `BlendMath`) |
| Change Pigeon 2 mount-pose rotation, tilt, or gravity subtraction | `OverPigeon` + `OverPigeonTest` |
| Change per-stage loop timing or overrun alerts | `LoopTimer` (`OvertureLoop`, `ChassisControlLoop`) |
| Bump WPILib / Phoenix 6 / PhotonLib versions | `build.gradle`, `vendordeps/*.json`, and `OvertureLib.json` |

## Math vs. Logic Map (enforced by `LibraryRulesTest`)

All equations, geometry, filters, and transcendental `Math.*` calls live in stateless `final` `*Math` utility classes (`<= 500` code lines/file, `<= 40` code lines/method, pure ASCII, and Javadoc on every type and non-override method/constructor across the whole library):

- **Localization (`com.overture.lib.math`)**: `Mat3`, `PoseFilterMath`, `SlipMath`, `BlendMath`, `VisionGateMath`, `TiltMath`, `AimRateMath`, `MovingTargetMath`, `AxisMath`.
- **Swerve control (`com.overture.lib.subsystems.swerve`)**: `ChassisFrameMath`, `AimMath`, `HeadingControlMath`, `DriveSteerCouplingMath`, `SampleTimeMath`, `StandstillMath`, `PoseProfileMath`, `YawRateDampingMath`, `CorridorMath`, `WheelRadiusMath`, `PoseToleranceMath`, `DodgeMath`.
- **Dynamics (`com.overture.lib.subsystems.swerve.dynamics`)**: `TractionMath`, `WheelForceMath`, `ChassisForceMath`.
- **Mechanisms (`com.overture.lib.subsystems.mechanisms`)**: `MechanismMath`, `DualEncoderMath`, `TurretMath`.
- **Energy & vision**: `BreakerThermalMath`, `CurrentBudgetMath`, `VisionSpeedMath`.

## Making changes safely

1. **Run desktop tests first:** `./gradlew test` exercises swerve dynamics, module conditioning,
   pose estimation, vision, `OverPigeon`, `Logging`, and `OvertureLoop` in a few seconds with no
   robot required.
2. **Format before committing:** `./gradlew spotlessApply` applies Google Java Format.
3. **Keep Java sources pure ASCII:** Linux CI builds Javadoc strictly in UTF-8; avoid em-dashes
   or curly quotes inside `.java` files.
4. **Update examples if you change public methods:** Files under `documentation/*/examples/` are
   plain copy-paste robot templates and are not compiled by Gradle.
