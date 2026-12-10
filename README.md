# OvertureLib

Team 7421's vendor library for FRC, built against **WPILib 2027** (currently
`2027.0.0-alpha-8`, for Systemcore) on **Java 25**.

The library is Java only. The C++ version was removed with the move to WPILib 2027.

## Versions

2027 is still in alpha, and the alphas rename packages and classes between releases, so
everything is pinned to one alpha rather than floating:

| Piece | Version | Where |
| ----- | ------- | ----- |
| WPILib | `2027.0.0-alpha-8` | `wpilibVersion` in `build.gradle` |
| `wpilibYear` | `2027_alpha7` | `OvertureLib.json` (GradleRIO alpha-8 keeps `2027_alpha7` for vendordep compatibility) |
| CTRE Phoenix 6 | `26.70.0-alpha-2` | `vendordeps/Phoenix6-26.70.0-alpha-2.json` |
| PhotonLib | `dev-v2027.0.0-alpha-2-88-g14cc2298` | `vendordeps/photonlib.json` |
| Commands v2 | ships with WPILib | `vendordeps/CommandsV2.json` |

WPILib 2027 alpha-8 remains compatible with the alpha-7 Phoenix 6 and PhotonLib `-88`
vendordeps ahead of the vendordep-breaking Beta 1 release. Move the rows together when
Beta 1 lands.

## Layout

Sources are in `src/main/java` and publish as `com.overture.lib:OvertureLib-java`. The root
package is `com.overture.lib`:

| Package | What is in it |
| ------- | ------------- |
| `gamepads` | `OverXboxController`, `OverConsole` |
| `math` | `SlipAwarePoseEstimator`, `VisionMeasurement`, interpolation, targeting while moving, axis filters |
| `motorcontrollers` | `OverTalonFX` |
| `robots` | `OverRobot`, `OvertureLoop`, `RobotConstants` |
| `sensors` | `OverCANCoder`, `OverPigeon` |
| `subsystems.leds` | `LedsManager` and its effects |
| `subsystems.swerve` | `SwerveChassis`, `SwerveChassisConfig`, `ModuleWiring`, `DriveControlMode`, `SwerveDodge`, `dynamics` (`DrivetrainDynamics`, `SwerveSetpointGenerator`, `GripEstimator`, `BatteryBudget`) |
| `subsystems.vision` | `OverVision`, `CameraConfig`, `LimelightHelpers` |
| `utils` | `Logging`, `LogSink`, `AllianceFlip`, assorted helpers |

## Conventions

- **Units are plain SI doubles**, matching WPILib Java itself: meters, meters per second,
  seconds, radians, volts, amps. Motor-native quantities stay in rotations, which is what
  Phoenix 6's `double` overloads expect.
- **Drive gains live on the Talon**, in the module's `DriveMotorConfig.Slot0` and in wheel
  rotations per second, not in a WPILib feedforward computed on the robot controller.
  [documentation/swerve](documentation/swerve/README.md) has the conversion.
- **Motors are configured up front.** Build the whole `TalonFXConfiguration` (ratios,
  gains, Motion Magic, limits, neutral mode, feedback sensor), pass it to the `OverTalonFX`
  constructor, and drive the motor with Phoenix control requests.
- **There is no simulation layer.** A simulator that runs the unmodified robot code is used
  instead.
- **`SwerveChassis` extends `SubsystemBase`**, configured declaratively from CAD facts via
  `SwerveChassisConfig`.
- **Path following is wired up in the robot project.** The library does not configure a
  path follower or depend on one, so a robot can follow paths with
  PathPlanner, BLine or anything else.
  [documentation/swerve](documentation/swerve/README.md) has a worked Java example of each.
- **Vision measurement noise is computed from geometry.** `SlipAwarePoseEstimator` shapes
  range, cross-range, and heading covariance automatically from tag count, distance,
  ambiguity, and Limelight yaw lag; tune overall camera weight with `trustScale` rather
  than hand-crafted standard-deviation matrices.
- `LimelightHelpers.java` is vendored from
  [limelightlib-wpijava](https://github.com/LimelightVision/limelightlib-wpijava) (v1.14).
  Only its `package` declaration and one malformed Javadoc tag were changed.

## Starting the robot and logs

Extend `OverRobot` instead of `TimedRobot` so `OvertureLoop` runs automatically on every 20 ms
tick (override `afterLoop()` for per-tick telemetry or dashboard updates). The library does not
start logging on its own — call `Logging.startLogging()` once from the robot's constructor:

```java
import com.overture.lib.robots.OverRobot;
import com.overture.lib.utils.Logging;

public class Robot extends OverRobot {
  public Robot() {
    Logging.startLogging();
  }
}
```

That starts Phoenix's signal logger (hoot files) and WPILib's data log manager (a wpilog
with the driver station, gamepads and NetworkTables). Pass `false` to skip the wpilog.

## Documentation

Start with the [Student Quickstart](documentation/quickstart/README.md) for a zero-to-driving
robot setup, or the [Architecture Guide](documentation/architecture.md) for a one-page mentor map
of the 20 ms loop, hardware seams, and where to make changes. Topic guides and example robot code
live in [documentation/](documentation/README.md). The examples are based on Shelby's code and
are not compiled by this build.

## Building

```bash
./gradlew build
```

The build needs **JDK 25**. Gradle is 9.4.1, through the wrapper.

Releases ship the Java artifacts and nothing else, so `OvertureLib.json` declares empty
`cppDependencies` and `jniDependencies`.

The WPILib version is pinned, so `-PreleaseMode` only chooses which Maven repositories
are searched: the release ones with it, the development ones without.

## Tests

```bash
./gradlew test
```

Some tests drive classes that talk to real WPILib devices — the LED strip, the driver
station — so the test JVM brings up the simulation HAL. WPILib publishes no `-jni`
jars; the JNI shims live inside the `-cpp` zips, so `extractTestNatives` unpacks them into
`build/testNatives` and `test` puts that on `java.library.path`. This is the same thing
GradleRIO does with `build/jni/release` before a simulation, done by hand because this
project is a plain Java library and does not use GradleRIO.

Two constraints those tests run into, both inherited from the HAL:

- **Only one `AddressableLED` may exist per program**, inherited from the HAL. Every LED test therefore shares the strip built by `SharedTestLeds`, carved into
  disjoint slices so they cannot disturb each other.
- **A PWM channel stays claimed for the life of the JVM**, so tests cannot each allocate
  their own.

Formatting is enforced by Spotless (`googleJavaFormat`):

```bash
./gradlew spotlessApply
```

## Vendor dependencies

Java vendor dependencies are read directly out of `vendordeps/*.json` at configuration
time. Adding or bumping a vendordep JSON is all that is needed — there is no second list
to update.

Currently: WPILib Commands v2, CTRE Phoenix 6 and PhotonLib.

`LimelightHelpers` parses JSON with Jackson, which WPILib 2027 no longer puts on a robot's
classpath (it moved to avaje-jsonb). `OvertureLib.json` therefore lists Jackson as a Java
dependency, so robot projects get it from Maven Central along with the library.

## Updating a robot from a 2026 release

The library's own package and class names are unchanged. What changes is what WPILib 2027
changed underneath it:

- **WPILib packages moved** from `edu.wpi.first.*` to `org.wpilib.*`, and a robot needs
  Java 25 and the 2027 vendordeps listed above.
- **`ChassisSpeeds` is `ChassisVelocities` and `SwerveModuleState` is
  `SwerveModuleVelocity`**, so every library method that took or returned one now uses
  the new type. Their fields are `vx`, `vy`, `omega` and `velocity`.
- **Vision is now a single `OverVision` subsystem instead of one `AprilTags` per camera.**
  `AprilTags` is gone. Pass `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`, the chassis,
  and a `List<CameraConfig>` (built via `CameraConfig.limelight(...)` or
  `CameraConfig.photon(...)` with the camera name and required `robotToCamera` transform — using the exact same
  robot-to-camera numbers `cameraToRobotSupplier` took before) to one `OverVision`
  instance. See [documentation/vision](documentation/vision/README.md).
- **`SwerveChassis` is configured declaratively via `SwerveChassisConfig` + `ModuleWiring`
  and uses `SlipAwarePoseEstimator` internally.** `SwerveBase` is gone, and
  `addVisionMeasurement(Pose2d, double, Matrix)` was replaced by
  `addVisionMeasurement(VisionMeasurement)`, which `OverVision` feeds automatically.
  `PhoenixDrivetrainIO` reads gravity-compensated linear acceleration from `OverPigeon`
  automatically (no manual acceleration overrides needed). See
  [documentation/swerve](documentation/swerve/README.md) and
  [documentation/pose-estimator](documentation/pose-estimator/README.md).
- **`OverRobot` now wires `OvertureLoop` instead of simulation.** Extend `OverRobot` instead of
  `TimedRobot` so tunables, `CommandScheduler`, and zero-lag post-flush hooks run automatically on
  every tick. Override `afterLoop()` (or `beforeLoop()`) instead of `robotPeriodic()`, and call
  `Logging.startLogging()` in the constructor, as shown above.
- **`OverContainer` is gone** along with it. Drop `implements OverContainer` from
  `RobotContainer`.
- **`RobotConstants.kTimingOffset` is gone.** Nothing in the library ever read it.
- **`OverTalonFX` lost its configuration setters.** Put the setting in the
  `TalonFXConfiguration` passed to the constructor instead:

  | Removed | In the configuration |
  | ------- | -------------------- |
  | `setSensorToMechanism`, `setRotorToSensorRatio` | `Feedback.withSensorToMechanismRatio`, `withRotorToSensorRatio` |
  | `setRemoteCANCoder`, `setFusedCANCoder`, `setSyncCANCoder` | `Feedback.withFeedbackRemoteSensorID` and `withFeedbackSensorSource` |
  | `configureMotionMagic` | `MotionMagic` |
  | `setTorqueCurrentLimit` | `TorqueCurrent` |
  | `setClosedLoopTorqueRamp` | `ClosedLoopRamps` |
  | `configureSoftwareLimitSwitch` | `SoftwareLimitSwitch` |
  | `configureNeutralMode` | `MotorOutput.withNeutralMode` |
  | `setContinuousWrap` | `ClosedLoopGeneral.ContinuousWrap` |
  | `getCTREConfig` | keep your own reference to the configuration |

  `setFollow`, the two update-frequency setters and `updateConnectionAlert` remain.
- **`SwerveModule.setDriveNeutralMode` and `restoreDriveNeutralMode` are gone.** X mode
  brakes through the drive request, so nothing used them.
- **The C++ library is gone.** Only `OvertureLib-java` is published.
- **The `simulation` package is gone**, and `OverVision` does not create simulated
  cameras.
- **`OverConsole` wraps a `CommandGenericHID` instead of extending it**, because WPILib
  made that class final, and it now exposes buttons only: `button(int)`, `isConnected()`
  and `updateTelemetry()`.
- **`OverXboxController.getHID()` is now a `CommandGenericHID`**, as in WPILib's own
  `CommandXboxController`. The raw `XboxController` is `getController()`.
- **`Rotation2d` no longer keeps full turns.** It stores cos and sin only, so 360 degrees
  reads back as zero. Nothing in the library relied on that, but robot code might.
- **`LedsManager` is unchanged to call**, but WPILib removed `AddressableLED.start()`, so the
  library no longer calls it. Check the channel number against the 2027 wiring.
