# OvertureLib

Team 7421's vendor library for FRC, built against **WPILib 2027** (currently
`2027.0.0-alpha-7`, for Systemcore) on **Java 25**.

**The Java library is the one that is built, tested and published.** The C++ sources remain
in the tree but have not been ported to WPILib 2027 yet: they still include the 2026
`frc/` headers and will not compile with `-PjavaOnly=false` until they are.

## Versions

2027 is still in alpha, and the alphas rename packages and classes between releases, so
everything is pinned to one alpha rather than floating:

| Piece | Version | Where |
| ----- | ------- | ----- |
| WPILib | `2027.0.0-alpha-7` | `wpilibVersion` in `build.gradle` |
| `wpilibYear` | `2027_alpha7` | `OvertureLib.json` |
| CTRE Phoenix 6 | `26.70.0-alpha-2` | `vendordeps/Phoenix6-26.70.0-alpha-2.json` |
| PhotonLib | `dev-v2027.0.0-alpha-2-88-g14cc2298` | `vendordeps/photonlib.json` |
| Commands v2 | ships with WPILib | `vendordeps/CommandsV2.json` |

PhotonLib is a development snapshot on purpose. Its only 2027 release,
`v2027.0.0-alpha-2`, was built for alpha 5 and does not link against alpha 7, and its
snapshots from `-89` onwards are built for alpha 8, which Phoenix 6 has no release for.
`-88` is the last snapshot built for alpha 7. Move all five rows together.

## Layout

| Language | Sources | Published artifact |
| -------- | ------- | ------------------ |
| C++ | `src/main/native/cpp`, `src/main/native/include` | `com.overture.lib:OvertureLib-cpp` (only with `-PjavaOnly=false`) |
| Java | `src/main/java` | `com.overture.lib:OvertureLib-java` |

The Java root package is `com.overture.lib`. Package names mirror the C++ include
directories, lowercased:

| C++ header | Java package |
| ---------- | ------------ |
| `OvertureLib/Gamepads/...` | `com.overture.lib.gamepads` |
| `OvertureLib/Math/...` | `com.overture.lib.math` |
| `OvertureLib/MotorControllers/...` | `com.overture.lib.motorcontrollers` |
| `OvertureLib/Robots/...` | `com.overture.lib.robots` |
| `OvertureLib/Sensors/...` | `com.overture.lib.sensors` |
| `OvertureLib/Subsystems/LedsManager/...` | `com.overture.lib.subsystems.leds` |
| `OvertureLib/Subsystems/Swerve/...` | `com.overture.lib.subsystems.swerve` |
| `OvertureLib/Subsystems/Vision/...` | `com.overture.lib.subsystems.vision` |
| `OvertureLib/Utils/...` | `com.overture.lib.utils` |

## Conventions in the Java port

- **Units are plain SI doubles**, matching WPILib Java itself: meters, meters per second,
  seconds, radians, volts, amps. Motor-native quantities stay in rotations, which is what
  Phoenix 6's `double` overloads expect.
- **Drive gains live on the Talon**, in the module's `DriveMotorConfig.Slot0` and in wheel
  rotations per second, not in a WPILib feedforward computed on the robot controller.
  [documentation/swerve](documentation/swerve/README.md) has the conversion.
- **There is no simulation layer in the Java library.** The C++ `Simulation/` classes have
  no Java counterpart; a simulator that runs the unmodified robot code is used instead.
- **`SwerveBase` extends `SubsystemBase`.** C++ mixes the two in via multiple inheritance,
  which Java does not have, so the hierarchy is `SubsystemBase` → `SwerveBase` →
  `SwerveChassis` → your drivetrain.
- **Path following is wired up in the robot project.** The library does not configure a
  path follower or depend on one, in either language, so a robot can follow paths with
  PathPlanner, BLine or anything else.
  [documentation/swerve](documentation/swerve/README.md) has a worked Java example of each.
- **Standard deviations are `Matrix<N3, N1>`** (built with `VecBuilder.fill`) rather than
  the C++ `wpi::array<double, 3>`, because that is what the WPILib pose estimator takes.
- `LimelightHelpers.java` is vendored from
  [limelightlib-wpijava](https://github.com/LimelightVision/limelightlib-wpijava) (v1.14).
  Only its `package` declaration and one malformed Javadoc tag were changed.

## Starting the logs

The library does not start logging on its own. Call `Logging.startLogging()` once, from
the robot's constructor:

```java
import com.overture.lib.utils.Logging;
import org.wpilib.framework.TimedRobot;

public class Robot extends TimedRobot {
  public Robot() {
    Logging.startLogging();
  }
}
```

That starts Phoenix's signal logger (hoot files) and WPILib's data log manager (a wpilog
with the driver station, gamepads and NetworkTables). Pass `false` to skip the wpilog.

## Documentation

Guides and example robot code live in [documentation/](documentation/README.md). The
examples are based on Shelby's code and are not compiled by this build.

## Building

```bash
./gradlew build                    # Java only, the default
./gradlew build -PjavaOnly=false   # Java and the whole native toolchain
```

**Java only is the default**, set by `javaOnly=true` in `gradle.properties`, because the
library is being phased over to Java. It skips `config.gradle`, the native component and
the C++ publications, which also makes iteration on the Java sources much faster. The C++
build configuration is kept up to date with the 2027 vendor template, but the C++ sources
themselves still need porting before `-PjavaOnly=false` compiles.

The build needs **JDK 25**. Gradle is 9.4.1, through the wrapper.

The flag is read by value, not by presence. `hasProperty` alone is also true for
`javaOnly=false`, and a property set in `gradle.properties` cannot be unset from the
command line, so there would be no way back to a C++ build short of editing the file. A
bare `-PjavaOnly` still means Java only, which is what both CI workflows pass.

**CI builds Java only** as well, and the C++ jobs are commented out rather than deleted,
so released versions from here on ship the Java artifacts and nothing else.
`OvertureLib.json` declares an empty `cppDependencies` to match, because advertising
binaries that are never published makes every C++ platform 404 rather than just the
unbuilt ones.

To put C++ back: port `src/main/native` to the 2027 headers, uncomment the `build-docker` and `build-host` jobs in both workflows, set
`javaOnly=false` in `gradle.properties`, and restore the `cppDependencies` block in
`OvertureLib.json` (see git history for the exact block).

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
project uses NativeUtils rather than GradleRIO.

Two constraints those tests run into, both inherited from the HAL:

- **Only one `AddressableLED` may exist per program**, inherited from the HAL. Every LED test therefore shares the strip built by `SharedTestLeds`, carved into
  disjoint slices so they cannot disturb each other.
- **A PWM channel stays claimed for the life of the JVM**, so tests cannot each allocate
  their own.

Formatting is enforced by Spotless (`googleJavaFormat` for Java, `eclipseCdt` for C++):

```bash
./gradlew spotlessApply
```

## Vendor dependencies

Java vendor dependencies are read directly out of `vendordeps/*.json` at configuration
time, so the Java and C++ builds always consume the same vendor versions. Adding or
bumping a vendordep JSON is all that is needed — there is no second list to update.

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
- **`AprilTags` takes an `org.wpilib.fields.Field`** where it took an
  `AprilTagFieldLayout`, which no longer exists. Load one with
  `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`.
- **`OverRobot` is gone.** It only existed to drive the simulation. Extend `TimedRobot`
  and call `Logging.startLogging()` in the constructor, as shown above.
- **`RobotConstants.kTimingOffset` is gone.** Nothing in the library ever read it.
- **The `simulation` package is gone**, and `AprilTags` no longer creates simulated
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
