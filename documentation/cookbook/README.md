# OvertureLib Student Cookbook

Short copy-paste recipes (3-8 lines each) for common robot behaviors, plus the exact telemetry keys to watch in AdvantageScope / Phoenix Tuner.

---

## 1. Built-In Teleop Gyro Yaw-Rate Damping

`SwerveChassis` automatically runs a 100 Hz low-pass-filtered gyro yaw-rate damper during teleop whenever no rotation rate is commanded (`|desired.omega| <= 0.02 rad/s`). No extra command binding is needed in `RobotContainer` — it suppresses weight-transfer yaw drift and defender pushes without straight-line jitter and never snaps back after shooting or manual turns. It automatically bypasses autonomous, `driveToPose`, X-mode, and SysId.

```java
// Enabled automatically by default. To tune or disable (e.g. while checking Pigeon polarity):
SwerveChassisConfig config = SwerveChassisConfig.builder()
    // ...
    .disableYawRateDamping() // or .yawRateDamping(new YawRateDampingMath.Config(...))
    .build();
```

**Watch in logs:** `/Swerve/YawRateDamping/Active`, `/Swerve/YawRateDamping/OmegaRadPerSec`.

---

## 2. Drive Smoothly to a Field Pose (`driveToPose`)

Zero-tuning point-to-point holonomic pose controller using your robot's `ChassisProfile` limits. Holds the pose while a button is held, or chains `.untilAtGoal()` in autonomous.

```java
// Teleop button hold:
driver.a().whileTrue(chassis.driveToPose(() -> AllianceFlip.flipIfRed(scoringPose)));

// Autonomous sequence with staged mechanism trigger:
DriveToPoseCommand align = chassis.driveToPose(() -> scoringPose);
Command scoreStep = align.untilAtGoal();
// Trigger elevator/arm early once within 0.40 m and 15 deg:
Trigger readyToPreRaise = new Trigger(() -> align.withinTolerance(0.40, Rotation2d.fromDegrees(15)));
```

**Watch in logs:** `/Swerve/DriveToPose/TargetPose`, `/Swerve/DriveToPose/DistanceMeters`, `/Swerve/DriveToPose/AtGoal`.

---

## 3. Shoot on the Move (`ShotSolver` + `aimAtMovingTarget`)

Compensates for robot velocity, off-center/rear shooter swing (`omega x r`), and release latency in one object, replacing fixed speed gates with a physical predicted-miss radius check.

```java
ShotSolver hubSolver = new ShotSolver(
    distanceToFlightTimeTable,
    new Translation2d(-0.30, 0.0), // rear-mounted shooter offset (robot frame)
    Rotation2d.PI,                 // rear face aims at target
    0.03);                         // 30 ms feeder/release latency

AimAtMovingTargetCommand aim = chassis.aimAtMovingTarget(
    hubSolver, () -> AllianceFlip.flipIfRed(hubTargetMeters), 0.70);

// In your shooter/indexer command:
ShotSolution sol = aim.getLatestSolution();
double rangeMeters = sol.virtualDistanceMeters();
boolean readyToFeed = aim.isWithinMissRadius(0.25);
```

**Watch in logs:** `/Swerve/ShotSolver/VirtualTarget`, `/Swerve/ShotSolver/VirtualDistanceMeters`, `/Swerve/ShotSolver/PredictedMissMeters`.

---

## 4. Drive Cleanly Through Narrow Corridors (`corridorAssist`)

Centers the robot on a narrow passage (trench, bridge, or lane), snaps heading to the nearest passage axis (forwards or backwards), and caps speed inside the corridor while leaving driver forward/reverse control active.

```java
FieldCorridor blueLeftLane = FieldCorridor.between(
    new Translation2d(4.0, 1.0), new Translation2d(6.0, 1.0),
    0.55,  // half-width (m)
    0.45,  // approach capture margin (m)
    2.5);  // max speed inside corridor (m/s)
List<FieldCorridor> lanes = List.of(
    blueLeftLane,
    blueLeftLane.mirroredAcrossWidth(fieldWidthMeters),
    blueLeftLane.rotated180(fieldLengthMeters, fieldWidthMeters));

RobotModeTriggers.teleop().whileTrue(chassis.corridorAssist(lanes));
```

**Watch in logs:** `/Swerve/CorridorAssist/Active`, `/Swerve/CorridorAssist/LateralErrorMeters`.

---

## 5. Run a 100 Hz Custom Trajectory / Pose Controller (`followHighRate`)

`SwerveChassis` already runs `DrivetrainDynamics`, `DriveToPoseCommand`, and all `SpeedModifier`s at **100 Hz** on a `Notifier` against 200/250 Hz odometry. Plug in a custom path/trajectory follower with wheel-force feedforward in one call:

```java
Command follow = chassis.followHighRate(state -> {
  ChassisVelocities speeds = myFollower.calculateSpeeds(state.pose(), state.timestampSeconds());
  ChassisForces forces = ChassisForces.fromPerWheelRobotRelative(fxNewtons, fyNewtons);
  return HighRateChassisController.ControlOutput.of(speeds, forces);
});
```

**Watch in logs:** `/Swerve/LoopTime/ControlStepsPerLoop` (~2 per 20 ms tick), `/Swerve/Chassis/PoseEstimator/OdometrySamplesPerLoop` (~4-5).

---

## 6. Whole-Robot Energy Budget & Main-Breaker Protection (`EnergyBudget`)

Protects the 120 A main breaker during sustained all-mechanism stress by tracking thermal damage across PDH + mechanisms and throttling lower-priority subsystems first.

```java
// In Chassis config builder:
SwerveChassisConfig.builder()
    .powerDistribution(pdh)
    .mainBreakerRatingAmps(120.0)
    // ...

// Register any OvertureLib mechanism in one line (also available as .energyBudget(...) in its Config.builder):
elevator.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical);
intake.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityAuxiliary);

// For custom non-BaseMechanism subsystems, register a callback directly and dispatch blocking
// Phoenix apply(...) writes via HardwareConfigQueue.enqueue(...):
chassis.getEnergyBudget().registerConsumer(
    "CustomShooter", EnergyBudget.kPriorityCritical, 40.0, 120.0, customShooter::setSupplyLimitAmps);
```

**Watch in logs:** `/Energy/BreakerHeat`, `/Energy/TotalCurrentA`, `/Energy/DriveCeilingA`.

---

## 7. Disabled Auto-Coast & Pit-Mode Toggle (`setCoastRequest`)

By default (`CoastRequest.AUTOMATIC`), swerve motors switch to Coast 0.5 s after coming to rest while disabled (easy to push in pits) and snap immediately back to Brake on enable.

```java
// Keep Brake locked on steep ramps/benches when needed:
chassis.setCoastRequest(CoastRequest.ALWAYS_BRAKE);
// Or restore automatic pit coasting:
chassis.setCoastRequest(CoastRequest.AUTOMATIC);
```

**Watch in logs:** `/Swerve/Chassis/Coasting`.

---

## 8. Wheel-Radius Characterization & Steer SysId

Measure worn tire radius in 10 seconds on competition carpet without taking modules apart:

```java
// Bind in test mode; hold for 2-3 full rotations on carpet:
driver.start().whileTrue(chassis.wheelRadiusCharacterization());
// Steer SysId:
driver.x().whileTrue(chassis.steerSysIdQuasistatic(SysIdRoutine.Direction.kForward));
driver.y().whileTrue(chassis.steerSysIdDynamic(SysIdRoutine.Direction.kForward));
```

**Watch in logs:** `/Swerve/Characterization/WheelDiameterInches`, `/Swerve/Characterization/WheelRadiusMeters`.

---

## 9. Starting-Line Auto Alignment Alert (`startPoseAlert`)

Alerts field crew while disabled if the robot's vision-fused pose disagrees with the selected autonomous routine's starting pose.

```java
StartPoseAlert startAlert = chassis.startPoseAlert(
    this::getSelectedAutoStartPose, 0.25, Rotation2d.fromDegrees(10.0));
// Optional LED feedback:
boolean offMark = startAlert.isMismatchActive();
```

**Watch in logs:** `/Swerve/StartPoseAlert/Mismatch`, `/Swerve/StartPoseAlert/PositionErrorMeters`.

---

## 10. Vision Target Status & Alliance Pipelines (`OverVision`)

Eliminate direct `LimelightHelpers` calls from robot code:

```java
CameraConfig.Limelight front = CameraConfig.limelight("limelight-front", robotToFront)
    .withModel(LimelightModel.LL4)
    .withAlliancePipelines(0, 1); // Blue pipeline 0, Red pipeline 1

// LEDs or readiness trigger:
boolean seesTag = vision.hasAnyTarget();
int tags = vision.getCameraTagCount("limelight-front");
```

**Watch in logs:** `/Vision/HasAnyTarget`.

---

## 11. Record and Replay a Match Trace Offline (`InputRecorder`)

Capture per-loop drivetrain and vision inputs on the robot, save on disable, and reproduce the exact fused pose sequence to `< 1e-6 m` inside JUnit:

```java
// Record on robot or sim:
InputRecorder recorder = new InputRecorder();
chassis.setInputRecorder(recorder);
// On disable:
recorder.save(Path.of("/U/logs/match_replay.csv"));

// Offline in JUnit:
List<InputFrame> frames = InputRecorder.load(Path.of("match_replay.csv"));
List<Pose2d> poses = SwerveChassis.replay(chassisConfig, frames);
```

---

## 12. Loop Timing & Motor Thermal Alerts (`LoopTimer`)

`OvertureLoop` and `SwerveChassis` automatically time each stage using monotonic wall time and alert on overruns (> 20 ms) or hot drive/turn motors (> 80 C default, tunable via `motorTempWarnC(...)`).

**Watch in logs:** `/Swerve/LoopTime/Total`, `/Swerve/LoopTime/Sensors`, `/Swerve/LoopTime/Odometry`, `/Swerve/LoopTime/Dynamics`, `/Swerve/Modules/<n>/DriveTempC`.

---

## 13. Ready-to-Use Competition Mechanisms (`com.overture.lib.subsystems.mechanisms`)

Build elevators, arms/wrists/hoods, wrap-around or dual-encoder CRT turrets (two differently geared CANcoders that find absolute multi-turn angle on boot), flywheels, and rollers in one fluent builder. Every mechanism automatically wires `EnergyBudget` battery current sharing, batched CAN reads, disconnect/over-temperature alerts, SysId characterization, and `Logging`:

```java
TurretMechanism turret = new TurretMechanism(
    TurretMechanism.Config.builder("Turret", 26, mechBus)
        .gearRatio(50.0)
        .rangeDegrees(-205.0, 205.0) // soft limits with 50 deg overlap behind the robot
        .pid(68.0, 0.0, 2.0).feedforward(0.0, 4.88).motionMagic(2.2, 14.0)
        .currentLimitsAmps(60.0, 35.0) // stator (torque/heat), supply (battery)
        .dualEncoders(DualEncoderConfig.of(enc1, enc2, 100.0, 28.0, 26.0))
        .build());
turret.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical);
turret.setDefaultCommand(
    turret.trackSolution(this::solveHubShot, () -> chassis.getEstimatedPose().getRotation()));
```

See [documentation/mechanisms/README.md](../mechanisms/README.md) for plain-English explanations of all terms (hysteresis, deadband, PID/feedforward, stator vs. supply limits, CRT dual encoders) and copy-paste recipes for all five mechanisms.

**Watch in logs:** `/<Name>/AngleDeg` or `/<Name>/HeightM` or `/<Name>/VelocityRps`, `/<Name>/SupplyCurrentA`, `/Turret/DualEncoder/ResidualDeg`.

---

## 14. Alliance-Aware Swerve Dodge (`SwerveDodge` / Matador Cut)

Hold `RB` and flick the Right Stick in any 2D field direction to arc around a defender while keeping Left-Stick driving uninterrupted. Releasing `RB` mid-arc stops immediately for a quick lane change; keeping `RB` held finishes the 180-degree return back onto your original line.

```java
// Default feel (live-tunable under /Tunables/Swerve/Dodge/...):
driver.rightBumper().whileTrue(chassis.dodge(driver.rightBumper()::getAsBoolean, driver));

// Optional custom feel in SwerveChassisConfig.builder():
SwerveDodge.Config dodgeCfg = new SwerveDodge.Config();
dodgeCfg.maxDodgeMeters = 1.0;
// .dodgeConfig(dodgeCfg)
```

**Watch in logs:** `/Swerve/Chassis/Dodge/Active`.

---

## 15. Driver & Operator Controllers (`OverXboxController` & `OverConsole`)

Adds radial stick deadzones, non-conflicting chorded bumper/trigger helpers (`leftBumperOnly`, `rightBumperOnly`, `bothBumpers`, `leftTriggerOnly`, `rightTriggerOnly`, `bothTriggers`), rumble commands, and automatic Driver Station disconnect alerts.

```java
OverXboxController driver = new OverXboxController(0, 0.12, 0.15);
OverConsole operator = new OverConsole(1);

// Non-conflicting bumper bindings + snap-to-heading + rumble alert:
driver.leftBumperOnly().whileTrue(chassis.scaleSpeed(0.45));
driver.bothBumpers().whileTrue(chassis.holdXMode());
driver.a().onTrue(driver.getRumbleCommand(0.6).withTimeout(0.25));
operator.button(1).whileTrue(elevator.holdMeters(1.20));

// Call once per tick in OverRobot.afterLoop():
driver.updateTelemetry();
operator.updateTelemetry();
```

**Watch in logs:** `/Controllers/XboxController-0/IsConnected`, `/Controllers/ConsolePad-1/IsConnected`.

---

## 16. Addressable LEDs with Named Slices (`LedsManager`)

Splits one physical PWM LED strip into named zones (with optional `reversed = true` for U-shaped strips) and drives them with built-in commands like `StaticEffect` and `BlinkEffect`.

```java
LedsManager leds = new LedsManager(0, 40, Map.of(
    "all", new LedsManager.LedStripRange(0, 39),
    "left", new LedsManager.LedStripRange(0, 19),
    "right", new LedsManager.LedStripRange(20, 39, true)));

leds.setDefaultCommand(new StaticEffect(leds, "all", new Color8Bit(0, 80, 255)));

// Fast green blink while vision sees an AprilTag:
new Trigger(vision::hasAnyTarget)
    .whileTrue(new BlinkEffect(leds, "all", new Color8Bit(0, 255, 0), 0.35));
```

Pass `addRequirement = false` to `StaticEffect` / `BlinkEffect` when lighting separate slices
(`"left"` and `"right"`) in parallel without cancelling each other.

---

## 17. Heading Lock & Aim-at-Point (`aimAt` / `aimAtPoint`)

Locks robot heading to a fixed field angle or tracks a field target point while the driver keeps
full 2D translation control. Uses `HeadingController` derived automatically from your
`ChassisProfile` (no PID tuning required).

```java
// Snap to 0 deg (alliance-flipped) while holding B:
driver.b().whileTrue(chassis.aimAt(() -> AllianceFlip.flipIfRed(Rotation2d.kZero)));

// Point the front of the robot continuously at a field target:
driver.x().whileTrue(chassis.aimAtPoint(() -> AllianceFlip.flipIfRed(targetMeters)));
```

---

## 18. Dynamic Center-of-Mass Anti-Tip (`centerOfMass` + Mechanism Extension)

Feeds live elevator height or arm angle into `SwerveChassisConfig.Builder.centerOfMass(...)` so
`DrivetrainDynamics` shifts its 3D weight-transfer model in real time and softens acceleration
automatically whenever your superstructure is extended.

```java
// Pass a supplier returning live robot-frame COM (x, y, z) in meters:
Supplier<Translation3d> liveCom = () -> {
  double t = elevator.getExtensionFraction(); // 0.0 stowed -> 1.0 fully raised
  return new Translation3d(0.0, 0.0, 0.20 + 0.35 * t);
};
// In SwerveChassisConfig.builder():
// .centerOfMass(liveCom)
```

For a folding intake pivot (e.g., stowed at `80 deg`, deployed at `4 deg`), use
`pivot.getFractionBetween(80.0, 4.0)` to interpolate X/Z shift cleanly.

---

## 19. Full Shoot-on-the-Move Superstructure (Turret + Hood + Flywheel + Indexer)

Combines `ShotSolver` with `TurretMechanism`, `ArmMechanism` (hood), `FlywheelMechanism`, and
`RollerMechanism` (indexer) so every mechanism tracks the same motion-compensated `ShotSolution`
and only fires when aim, hood angle, flywheel speed, and predicted miss radius are all ready.

```java
// Evaluate once per loop (or cache in a helper):
ShotSolution sol = hubSolver.solve(
    chassis.getEstimatedPose(),
    chassis.getCurrentFieldSpeeds(),
    AllianceFlip.flipIfRed(hubTargetMeters));

turret.setDefaultCommand(
    turret.trackSolution(() -> sol, () -> chassis.getEstimatedPose().getRotation()));
hood.setDefaultCommand(hood.trackShotSolution(() -> sol, Ballistics.kHoodDeg));
flywheel.setDefaultCommand(flywheel.trackShotSolution(() -> sol, Ballistics.kFlywheelRps));

BooleanSupplier shotReady = () ->
    sol.valid()
        && turret.isAimed()
        && sol.isWithinMissRadius(
            turret.getFieldMuzzleHeading(chassis.getEstimatedPose().getRotation()), 0.25)
        && hood.isAtAngleFor(sol, Ballistics.kHoodDeg)
        && flywheel.isAtSpeedFor(sol, Ballistics.kFlywheelRps);

driver.rightTrigger().whileTrue(indexer.runVoltsWhen(shotReady, 11.5));
```

---

## 20. Mechanism Homing, Gentle Slow Moves & Live Match Trim

Every positional mechanism (`ElevatorMechanism`, `ArmMechanism`, `TurretMechanism`) supports
hard-stop homing, non-blocking Dynamic Motion Magic slow moves, and live operator trim offsets
without redeploying code.

```java
// Hard-stop homing on startup or pit button:
operator.button(8).onTrue(hood.homeCommand());

// Gentle 30%-speed move to compress a game piece or climb smoothly:
operator.button(5).whileTrue(arm.goToDegreesSlow(12.0, 0.30, 0.30));

// Live operator trim (+/- 1 deg on hood, +/- 2 RPS on flywheel):
operator.button(9).onTrue(Commands.runOnce(() -> hood.addOffsetDegrees(1.0)));
operator.button(10).onTrue(Commands.runOnce(() -> flywheel.addOffsetRps(2.0)));
```

---

## 21. Mechanism SysId Characterization (`sysIdQuasistatic` / `sysIdDynamic`)

Every `BaseMechanism` ships with pre-wired WPILib `SysIdRoutine` commands (linear meters for
elevators, angular rotations for arms/turrets/flywheels/rollers):

```java
// Bind in test mode and record a .wpilog via Logging.startLogging():
driver.a().whileTrue(elevator.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
driver.b().whileTrue(elevator.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
driver.x().whileTrue(elevator.sysIdDynamic(SysIdRoutine.Direction.kForward));
driver.y().whileTrue(elevator.sysIdDynamic(SysIdRoutine.Direction.kReverse));
```

---

## 22. Wire PathPlanner Autonomous at 100 Hz (`followHighRate` + `ChassisForces`)

Evaluates a `PathPlannerTrajectory`, `PPHolonomicDriveController`, and per-wheel `ChassisForces`
feedforward at **100 Hz** against fresh 250 Hz odometry. See the full template in
[PathPlannerConfig.java](../swerve/examples/PathPlannerConfig.java) (which also configures
`AutoBuilder` with per-wheel `ChassisForces`) and
[Swerve & Path Following](../swerve/README.md#pathplanner).

```java
Command follow = chassis.followHighRate(state -> {
  PathPlannerTrajectoryState goal = trajectory.sample(state.timestampSeconds() - startSec);
  ChassisVelocities speeds = ppController.calculateRobotRelativeSpeeds(state.pose(), goal);
  ChassisForces forces = ChassisForces.fromPerWheelRobotRelative(
      goal.feedforwards.robotRelativeForcesXNewtons(),
      goal.feedforwards.robotRelativeForcesYNewtons());
  return HighRateChassisController.ControlOutput.of(speeds, forces);
}).until(() -> Timer.getTimestamp() - startSec >= trajectory.getTotalTimeSeconds());
```

---

## 23. Wire BLine Autonomous at 100 Hz (`BLinePaths` + `followHighRate`)

Runs BLine's `FollowPathV2` inside `chassis.followHighRate(...)` at **100 Hz**. Use
`resetAndFollow(...)` on the **first** path of an auto only so later segments keep vision-fused
pose updates. See [BLinePaths.java](../swerve/examples/BLinePaths.java) and
[Swerve & Path Following](../swerve/README.md#bline).

```java
BLinePaths paths = new BLinePaths(chassis);
Command auto = Commands.sequence(
    paths.resetAndFollow("Part1"), // 100 Hz via followHighRate + initial pose reset
    paths.follow("Part2"));        // 100 Hz via followHighRate (no pose reset)
```
