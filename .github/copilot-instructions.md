# Copilot Instructions for OvertureLib

OvertureLib (`com.overture.lib`) is Team 7421's Java-only FRC vendor library built against **WPILib 2027** (`2027.0.0-alpha-8`, Systemcore) on **Java 25** with Gradle `9.4.1`.

## Build, Test, and Lint Commands

Use `./gradlew` on Linux/macOS and `.\gradlew.bat` on Windows:

- **Full build (compile, tests, strict Javadoc, artifacts):** `./gradlew build`
- **All unit tests:** `./gradlew test`
- **Single test class:** `./gradlew test --tests "com.overture.lib.subsystems.mechanisms.TurretMechanismTest"`
- **Single test method:** `./gradlew test --tests "com.overture.lib.subsystems.swerve.SwerveDodgeTest.myMethod"`
- **Architecture / code-rules gate:** `./gradlew test --tests "com.overture.lib.testing.LibraryRulesTest"`
- **Javadoc validation (public/protected + private):** `./gradlew javadoc javadocPrivateCheck`
- **Format Java, Gradle, and Markdown (Spotless / Google Java Format):** `./gradlew spotlessApply`
- **Format check without editing:** `./gradlew spotlessCheck`

CI (`.github/workflows/build_check.yml`) runs `./gradlew spotlessApply` followed by `./gradlew build -PreleaseMode`.

## High-Level Architecture

- **20 ms zero-lag loop:** `OverRobot` runs `OvertureLoop.executeCycle()` inside a `final` `robotPeriodic()`: (1) update `/Tunables`, (2) `CommandScheduler.run()` (subsystems read sensors, commands set intents/modifiers), (3) post-flush hooks (`SwerveChassis.flushOutputs()` resolves intents through `DrivetrainDynamics` and writes hardware on the same tick).
- **High-rate swerve internals:** `OdometrySampler` + `OdometryQueue` sample CANivore swerve and Pigeon 2 signals at 200/250 Hz via blocking `waitForAll`. `ChassisControlLoop` runs a 100 Hz `Notifier` evaluating active `SpeedModifier`s, `DriveToPoseCommand`, yaw-rate damping, `HighRateChassisController`, and `DrivetrainDynamics` (3D COM weight transfer, tire friction circles, online `GripEstimator`, live `BatteryBudget`).
- **Localization and vision:** `SwerveChassis` owns `SlipAwarePoseEstimator` (3x3 ESEKF fusing odometry, IMU slip residuals, and delayed/out-of-order `VisionMeasurement`s with per-camera `CameraBiasLearner`). `OverVision` polls all `CameraConfig.Limelight` and `CameraConfig.Photon` cameras behind `VisionCamera` and feeds measurements in chronological order.
- **Default mechanisms:** `ElevatorMechanism`, `ArmMechanism`, and `TurretMechanism` extend `PositionalMechanism` -> `BaseMechanism`; `FlywheelMechanism` and `RollerMechanism` extend `BaseMechanism`. All share `MechanismBuilder`, `MechanismMotorConfig`, `CoastPolicy`, `SupplyCurrentPolicy`, alerts, `Logging`, and SysId.
- **Whole-robot power and async CAN writes:** `EnergyBudget` combines fast `BatteryBudget` sag limits and Miner's-rule `BreakerModel` thermal ceilings to allocate priority-tiered supply current limits across the drivetrain and registered mechanisms. All blocking Phoenix 6 config `apply(...)` writes serialize through `HardwareConfigQueue`.
- **Hardware seams:** Vendor APIs stay behind package-private seams (`DrivetrainIO`, `SwerveModuleIO`, `PigeonIO`, `VisionCamera`, `MechanismIO`, `DualEncoderIO`, `LogSink`) so all core logic is unit-tested in JUnit without Phoenix desktop natives.

## Key Conventions

- **Enforced by `LibraryRulesTest` (excluding vendored `LimelightHelpers.java`):**
  - Pure ASCII only in `src/main/java/**/*.java` (UTF-8 Javadoc builds fail on curly quotes or em-dashes).
  - Maximum **500 code lines/file** and **40 code lines/method** (excluding blanks and comments).
  - Every type and every non-override method/constructor of any visibility requires Javadoc; `javadoc` enforces `-Xdoclint:all -Xwerror`.
  - Every `*Math` class (and `Mat3`) must be `final`, stateless, and free of hardware/WPILib-subsystem imports. All transcendental `Math.*` calls (`sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `sqrt`, `pow`, `exp`, `log`, `hypot`, `cbrt`) must live inside `*Math` classes or `Mat3`.
- **Vendor-free declarative configs:** `SwerveChassisConfig.ResolvedModuleConfig`, `ModuleWiring`, `MechanismBuilder`, and `MechanismMotorConfig` store immutable library-owned values (e.g., library `NeutralMode`, `boolean` inversions). Phoenix 6 struct construction lives strictly in `PhoenixSwerveModuleIO` / `PhoenixSwerveConfigTranslator` and `PhoenixMechanismIO`, with optional raw `TalonFXConfiguration` / `CanCoderConfig` customizer callbacks as escape hatches.
- **Units:** Plain SI doubles (`m`, `m/s`, `s`, `rad`, `V`, `A`) matching WPILib Java; motor-native quantities remain in rotations/RPS where Phoenix 6 expects them.
- **Pinned vendordeps:** `build.gradle` reads Java vendor dependencies straight from `vendordeps/*.json`. When bumping WPILib 2027 alphas, update `wpilibVersion` in `build.gradle`, `vendordeps/*.json`, and `wpilibYear` in `OvertureLib.json` together.
- **Desktop test constraints:** `extractTestNatives` unpacks WPILib JNI shims to `build/testNatives` for HAL tests (LEDs, DriverStation); Phoenix natives are intentionally omitted. Only one `AddressableLED` may exist per JVM, so LED tests share `SharedTestLeds` on disjoint slices.
- **Path-follower agnostic & no in-library simulation:** PathPlanner/BLine wiring stays in robot projects (`documentation/swerve/examples/`), and simulation runs externally against unmodified robot code.
- **Examples are not compiled by Gradle:** Whenever you change a public API, update matching snippets in `documentation/` and `documentation/*/examples/`.

## Reference Pointers

- Domain terms and canonical naming (`_Avoid_` synonyms): [`GLOSSARY.md`](../GLOSSARY.md)
- System diagram and file-location map: [`documentation/architecture.md`](../documentation/architecture.md)
- Architectural trade-offs (`HardwareConfigQueue`, vendor-free configs): [`docs/adr/`](../docs/adr/)
