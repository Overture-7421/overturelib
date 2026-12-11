# OvertureLib

Team 7421's Java vendor library for FRC, built against **WPILib 2027** (`2027.0.0-alpha-8`,
for Systemcore) on **Java 25**.

## Versions

WPILib 2027 alphas rename packages and classes between releases, so every dependency is pinned
to one compatible alpha set:

| Piece | Version | Where |
| ----- | ------- | ----- |
| WPILib | `2027.0.0-alpha-8` | `wpilibVersion` in `build.gradle` |
| `wpilibYear` | `2027_alpha7` | `OvertureLib.json` (GradleRIO alpha-8 keeps `2027_alpha7` for vendordep compatibility) |
| CTRE Phoenix 6 | `26.70.0-alpha-2` | `vendordeps/Phoenix6-26.70.0-alpha-2.json` |
| PhotonLib | `dev-v2027.0.0-alpha-2-88-g14cc2298` | `vendordeps/photonlib.json` |
| Commands v2 | ships with WPILib | `vendordeps/CommandsV2.json` |

Move all rows together when upgrading to Beta 1 or newer releases.

## Package Layout

Sources live in `src/main/java` and publish as `com.overture.lib:OvertureLib-java`:

| Package | What is in it |
| ------- | ------------- |
| `energy` | `EnergyBudget`, `BreakerModel`, `SupplyCurrentPolicy`, `MechanismCurrentLimiter` |
| `gamepads` | `OverXboxController`, `OverConsole` |
| `math` | `SlipAwarePoseEstimator`, `VisionMeasurement`, `ShotSolver`, `ShotSolution`, `InterpolatingTable`, axis filters |
| `motorcontrollers` | `OverTalonFX` |
| `robots` | `OverRobot`, `OvertureLoop`, `RobotConstants` |
| `sensors` | `OverCANCoder`, `CanCoderConfig`, `OverPigeon` |
| `subsystems` | Shared `CoastPolicy`, `CoastRequest`, `NeutralMode` |
| `subsystems.leds` | `LedsManager`, `StaticEffect`, `BlinkEffect` |
| `subsystems.mechanisms` | `ElevatorMechanism`, `ArmMechanism`, `TurretMechanism`, `FlywheelMechanism`, `RollerMechanism`, `MechanismBuilder`, `AbsoluteEncoderConfig`, `DualEncoderConfig`, `HomingConfig`, `StallDetectionConfig` |
| `subsystems.swerve` | `SwerveChassis`, `SwerveChassisConfig`, `ModuleWiring`, `DriveControlMode`, `DriveToPoseCommand`, `CorridorAssistCommand`, `SwerveDodge`, `StartPoseAlert`, `InputRecorder`, and `dynamics` (`DrivetrainDynamics`, `SwerveSetpointGenerator`, `GripEstimator`, `BatteryBudget`) |
| `subsystems.vision` | `OverVision`, `CameraConfig`, `LimelightModel`, `LimelightMode`, `SingleTagStrategy`, `LimelightHelpers` |
| `utils` | `Logging`, `LogSink`, `AllianceFlip`, `HardwareConfigQueue`, `LoopTimer`, `PhoenixUtil`, `UtilityFunctions`, `WaitForButton` |

## Conventions

- **Units are plain SI doubles**, matching WPILib Java: meters, meters per second, seconds,
  radians, volts, and amps. Motor-native quantities stay in rotations/RPS where Phoenix 6
  expects them.
- **Declarative, vendor-free configs.** `SwerveChassisConfig` and `MechanismBuilder` take CAD
  facts and plain values, derive nominal feedforwards automatically, and keep Phoenix 6 structs
  behind hardware I/O seams (with optional `TalonFXConfiguration` customizer escape hatches).
  See [`docs/adr/0002-vendor-free-configs-with-phoenix-escape-hatches.md`](docs/adr/0002-vendor-free-configs-with-phoenix-escape-hatches.md).
- **Zero-lag 20 ms loop + 100 Hz swerve inner loop.** Extend `OverRobot` so `OvertureLoop`
  updates `/Tunables`, runs `CommandScheduler`, and flushes drivetrain outputs on the same tick,
  while `SwerveChassis` runs `DrivetrainDynamics` at 100 Hz against 250 Hz CANivore odometry.
- **Path-follower agnostic.** OvertureLib does not depend on PathPlanner or BLine; robot
  projects wire whichever follower they choose using the worked examples in
  [documentation/swerve](documentation/swerve/README.md).
- **Geometry-based vision noise.** `SlipAwarePoseEstimator` computes directional error bars
  (*covariance*) automatically from tag count, distance, image ambiguity, and camera delay — tune
  overall camera weight with `trustScale` instead of hand-crafted standard-deviation matrices.
- **External simulation.** There is no in-library simulation layer; unmodified robot code runs
  against an external physics simulator.
- `LimelightHelpers.java` is vendored from
  [limelightlib-wpijava](https://github.com/LimelightVision/limelightlib-wpijava) (v1.14) with
  only its `package` declaration and one malformed Javadoc tag changed.

## Starting the Robot and Logs

Extend `OverRobot` instead of `TimedRobot` so `OvertureLoop` runs automatically every 20 ms
(override `beforeLoop()` or `afterLoop()` for per-tick hooks). Call `Logging.startLogging()`
once in your robot's constructor to start Phoenix `.hoot` and WPILib `.wpilog` recording:

```java
import com.overture.lib.robots.OverRobot;
import com.overture.lib.utils.Logging;

public class Robot extends OverRobot {
  public Robot() {
    Logging.startLogging(); // pass false to skip WPILib .wpilog
  }
}
```

## Documentation

- [Student Quickstart](documentation/quickstart/README.md) — zero-to-driving robot setup
- [Student Cookbook](documentation/cookbook/README.md) — copy-paste recipes for every feature
- [Mechanisms Guide](documentation/mechanisms/README.md) — full configuration and options for
  elevators, arms/hoods, turrets, flywheels, and rollers
- [Full Documentation Index](documentation/README.md) — swerve, vision, pose estimator,
  alliance flip, and [Architecture Guide](documentation/architecture.md)
- [Domain Glossary](GLOSSARY.md) and [Architecture Decision Records](docs/adr/)

## Building and Testing

Requires **JDK 25** (Gradle 9.4.1 via the wrapper):

```bash
./gradlew build          # compile, run all tests, strict Javadoc, package artifacts
./gradlew test           # run JUnit 5 test suite (including LibraryRulesTest)
./gradlew spotlessApply  # format Java, Gradle, and Markdown (Google Java Format)
```

HAL-backed desktop tests (LEDs, Driver Station) unpack WPILib's desktop JNI shims from `-cpp`
zips into `build/testNatives` via `extractTestNatives` (no Phoenix desktop natives are needed).
Because the WPILib HAL allows only one `AddressableLED` per JVM and permanently claims PWM
channels, LED tests share `SharedTestLeds` on disjoint slices.

## Vendor Dependencies

Java vendor dependencies are read directly from `vendordeps/*.json` at Gradle configuration
time (currently Commands v2, CTRE Phoenix 6, and PhotonLib). Because WPILib 2027 replaced
Jackson with avaje-jsonb while `LimelightHelpers` still uses Jackson, `OvertureLib.json`
declares Jackson as a transitive Java dependency.
