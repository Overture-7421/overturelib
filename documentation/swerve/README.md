# Swerve and path following

OvertureLib builds the drivetrain. It does not choose how the robot follows paths: that is
wired up in the robot project, so a robot can use PathPlanner, BLine, both or neither
without the library carrying any of them.

## `SwerveChassisConfig.Builder` Options at a Glance

Tell `SwerveChassisConfig.builder()` the physical facts of your robot from CAD (size, motors,
gear ratios, weight, and CAN IDs). OvertureLib automatically calculates top speed, baseline motor
feedforward (`kV`), heading control, anti-tip weight transfer, carpet traction limits, and battery
protection from those numbers:

| Category | Builder Methods | What it means on the robot |
| -------- | --------------- | -------------------------- |
| **CAN & Gyro (IMU)** | `canBus(nameOrBus)`, `pigeonId(id)` or `pigeon(OverPigeon)` | Which CAN bus your drivetrain lives on and which Pigeon 2 gyro it reads. |
| **Size & Motors** | `moduleGeometryMeters(wheelbase, trackwidth)` or `moduleLocations(FL, FR, BL, BR)`, `drivetrain(driveMotor, [turnMotor,] driveRatio, turnRatio, wheelDiamM)`, `couplingGearRatio(ratio)` | Wheel spacing, motor types, gear ratios, and tire size. On *coaxial* modules (like SDS MK4i/MK4n), turning the steering motor slightly rolls the wheel — setting `couplingGearRatio` cancels that extra roll automatically. |
| **Weight & Anti-Tip** | `massKg(kg)`, `centerOfMass(Translation3d or Supplier<Translation3d>)` | Robot weight and balance point (COM). Pass a live supplier tied to your elevator or arm so the chassis softens stops when tall and avoids tipping. |
| **Four Corners** | `modules(fl, fr, bl, br)` using `ModuleWiring(name, driveId, turnId, canCoderId, offsetRot [, driveInv, turnInv])` | CAN IDs, zeroing offsets, and motor directions in FL, FR, BL, BR order. |
| **Battery & Breaker** | `currentLimitsAmps(statorA, supplyA)`, `powerDistribution(pdh)`, `mainBreakerRatingAmps(120.0)`, `batteryVoltageFloorV(9.4)` | Protects motors, prevents brownouts, and connects the drivetrain to `EnergyBudget`. |
| **Drive Feel & Alerts** | `driveControlMode(DriveControlMode)`, `yawRateDamping(...)` / `disableYawRateDamping()`, `dodgeConfig(...)`, `estimatorConfig(...)`, `motorTempWarnC(80.0)`, `controlLoopHz(100.0)` | Defaults: TorqueCurrentFOC drive, 100 Hz inner loop, straight-line gyro damping on, motor heat warning at 80 C. |
| **Advanced Escape Hatches** | `customizeDriveMotor(...)`, `customizeTurnMotor(...)`, `customizeCanCoder(...)` | Optional callbacks for tweaking raw Phoenix 6 settings directly if needed. |

## What a path follower plugs into

Every path follower asks for the same handful of things, and `SwerveChassis` already has
them as public methods:

| The follower wants | Give it | Notes |
| ------------------ | ------- | ----- |
| The robot pose | `chassis::getEstimatedPose` | Odometry fused with vision |
| A way to reset the pose | `chassis::resetPose` | Not `resetOdometry`, see below |
| The current speeds | `chassis::getCurrentSpeeds` | Robot relative |
| Somewhere to send speeds | `chassis::setTargetSpeeds` | Robot relative |
| The subsystem it requires | `chassis` | |

**`resetPose` or `resetOdometry`?** Today they do the same thing, but they mean different
things. A path follower resetting the pose says "the robot is here now", while
`resetOdometry` is also what heading resets and vision corrections go through. Hand a
follower `resetPose`, so that anything that should happen on a placement and not on a
correction has one place to live.

Speeds sent to `setTargetSpeeds` go through the exact same physics loop as the driver's:
active per-loop `SpeedModifier`s (`aimAt`, `scaleSpeed`, `dodge`) layer on top, and
`DrivetrainDynamics` / `SwerveSetpointGenerator` enforce COM weight transfer, tire traction,
and live battery budgeting before commanding the modules. Extend `OverRobot` (or call
`OvertureLoop.run()` once in `Robot.robotPeriodic()`) so tunables, commands, and
`chassis.flushOutputs()` run in order on the same 20 ms tick.

## How the Pigeon 2 Helps Track Position (`SlipAwarePoseEstimator`)

`SwerveChassis` tracks where the robot is on the field by combining wheel turns, 200 Hz gyro
heading, and AprilTag cameras inside [`SlipAwarePoseEstimator`](../pose-estimator/README.md).
The Pigeon 2 also has an *accelerometer* that feels pushes and acceleration. Because accelerometers
always feel gravity pulling down, `OverPigeon` automatically subtracts gravity and rotates the
reading into robot coordinates (`+X` forward, `+Y` left) so the estimator knows when wheels slip or
another robot hits you.

Whenever your Pigeon 2 is not mounted completely flat with `+X` forward and `+Z` up, calibrate its
**MountPose** in Phoenix Tuner X (or pass it to `OverPigeon`). If you change `MountPose` in code
after creating `OverPigeon`, call `pigeon.refreshMountPose()`.

### Estimator telemetry

| Path | Destination | Meaning |
| ---- | ----------- | ------- |
| `/Swerve/Chassis/PoseEstimator/Slipping` | `BOTH` | `true` when wheels are spinning or the robot was bumped |
| `/Swerve/Chassis/PoseEstimator/PositionStdDev` | `BOTH` | Estimated X/Y position error bar (1-sigma, in meters) |
| `/Swerve/Chassis/PoseEstimator/HeadingStdDev` | `BOTH` | Estimated heading error bar (1-sigma, in radians) |
| `/Swerve/Chassis/PoseEstimator/SlipMagnitude` | `LOG_ONLY` | How much the accelerometer disagrees with the wheels (`m/s^2`) |
| `/Swerve/Chassis/PoseEstimator/AcceptedVisionFrames` | `LOG_ONLY` | Total camera frames used to update position |
| `/Swerve/Chassis/PoseEstimator/RejectedVisionFrames` | `LOG_ONLY` | Total bad or outdated camera frames ignored |

## The examples

| File | What it is |
| ---- | ---------- |
| [Chassis.java](examples/Chassis.java) | Shelby's drivetrain. No path follower in sight |
| [PathPlannerConfig.java](examples/PathPlannerConfig.java) | Hands that chassis to PathPlanner |
| [BLinePaths.java](examples/BLinePaths.java) | Hands that chassis to BLine |

The chassis is the same for both followers. Each follower lives in one small class beside
it, in `frc.robot.Subsystems.Chassis`, and switching is a matter of which one
`RobotContainer` uses.

## PathPlanner

1. Install the vendordep in the robot project (WPILib: Manage Vendor Libraries, Install new
   libraries (online)):

    ```text
    https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib.json
    ```

2. Open the robot project in the PathPlanner app and fill in the robot config. It is saved
   to `src/main/deploy/pathplanner/settings.json`, which is what
   `RobotConfig.fromGUISettings()` reads. Nothing checks it against the chassis, so the
   numbers have to be kept in step by hand. For Shelby:

    | `settings.json` | Value | Matching `SwerveChassisConfig.Builder` call |
    | --------------- | ----- | ------------------------------------------- |
    | `robotMass` | `68.04` | `.massKg(68.04)` |
    | `driveGearing` | `7.03` | `.drivetrain(..., 7.03, ...)` |
    | `driveWheelRadius` | `0.0508` | `.drivetrain(..., UnitConversions.inchesToMeters(4.0))` (diameter = `2 * radius`) |
    | `maxDriveSpeed` | `4.541` | `chassis.getMaxModuleSpeed()` |
    | `flModuleX`, `flModuleY` | `0.282575`, `0.276225` | `.moduleGeometryMeters(wheelbase, trackwidth)` (half of each) |
    | `driveCurrentLimit` | `60.0` | `.currentLimitsAmps(120.0, 60.0)` (supply limit) |

3. Copy [PathPlannerConfig.java](examples/PathPlannerConfig.java) next to the chassis. It
   provides both **`followPathHighRate(chassis, path, resetPose)`** (runs PathPlanner trajectory
   sampling, holonomic PID, and per-wheel `ChassisForces` feedforward at **true 100 Hz** inside
   `chassis.followHighRate(...)`) and **`configure(chassis)`** (wires `AutoBuilder` with per-wheel
   `ChassisForces` for GUI-composed autos with `NamedCommands`):

    ```java
    public final Chassis chassis = new Chassis();
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        // Option 1: True 100 Hz PathPlanner path via chassis.followHighRate:
        PathPlannerPath leg1 = PathPlannerPath.fromPathFile("LeftToScore");
        Command highRateLeg = PathPlannerConfig.followPathHighRate(chassis, leg1, true);

        // Option 2: AutoBuilder (registers NamedCommands first, passes per-wheel ChassisForces):
        PathPlannerConfig.configure(chassis);
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
    ```

The path following gains are the two `PIDConstants` at the top of `PathPlannerConfig`.

## BLine

1. Install the vendordep in the robot project:

    ```text
    https://bline-metrics.edan-liahovetsky.workers.dev/vendor/BLine-Lib.json
    ```

    If that URL is down, BLine's README gives
    `https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/main/BLine-Lib.json` as
    the fallback.

2. Draw the paths in the [BLine editor](https://bline-web.pages.dev/). BLine loads them
   from `src/main/deploy/autos/paths/<name>.json`, and the default constraints from
   `src/main/deploy/autos/config.json`.

3. Copy [BLinePaths.java](examples/BLinePaths.java) next to the chassis. Both `resetAndFollow`
   and `follow` execute BLine's `FollowPathV2` inside `chassis.followHighRate(...)` at **100 Hz**
   against fresh 250 Hz odometry:

    ```java
    public final Chassis chassis = new Chassis();
    private final BLinePaths paths = new BLinePaths(chassis);
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    public RobotContainer() {
        autoChooser.setDefaultOption("None", Commands.none());
        autoChooser.addOption(
                "Left double pass (100 Hz)",
                Commands.sequence(
                        paths.resetAndFollow("LeftDoublePass1"),
                        paths.follow("LeftDoublePass2")));
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
    ```

Three things about BLine that the example is built around:

- **100 Hz by default via `followHighRate`.** `follow(...)` and `resetAndFollow(...)` step
  `FollowPathV2` inside `ChassisControlLoop`'s 100 Hz `Notifier`. If a path contains BLine event
  triggers that schedule WPILib commands (which must run on the main thread), use
  `paths.followWithEvents(...)` for that segment instead.
- **The pose reset belongs to the first path only.** BLine resets the pose every time a
  command built with a reset starts. `resetAndFollow` is for the first path of an auto and
  `follow` for the rest; a reset on a later path throws away what odometry and vision
  worked out on the way there.
- **A path file is read when its command is built**, and a missing one throws. Building
  the autos in the `RobotContainer` constructor, as above, makes that a crash at startup
  in the pits instead of at the start of a match.

The path following gains are the three `PIDController`s in `BLinePaths`. They are BLine's
suggested starting values and have not been tuned on a robot.
