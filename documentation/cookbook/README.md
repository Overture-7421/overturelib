# OvertureLib Student Cookbook

Short, copy-paste recipes (3-8 lines each) for common robot features, written in plain language
with the exact log names to watch in AdvantageScope or Phoenix Tuner.

---

## 1. Keep the Robot Driving Straight (Built-In Yaw-Rate Damping)

When you drive fast and aren't touching the turn stick, weight shifts or defender bumps can slowly
twist the robot off course. `SwerveChassis` automatically fixes this in teleop using **yaw-rate
damping**: whenever the turn stick is centered, it uses the Pigeon 2 gyro at 100 Hz to resist
unwanted twisting — without fighting you when you turn and without snapping back after a turn.
No extra code is needed in `RobotContainer`, and it automatically turns off during autonomous,
`driveToPose`, X-mode, and SysId.

```java
// On by default. To tune or turn off (for example, while checking gyro direction):
SwerveChassisConfig config = SwerveChassisConfig.builder()
    // ...
    .disableYawRateDamping() // or .yawRateDamping(new YawRateDampingMath.Config(...))
    .build();
```

**Watch in logs:** `/Swerve/YawRateDamping/Active`, `/Swerve/YawRateDamping/OmegaRadPerSec`.

---

## 2. Auto-Align to a Field Spot (`driveToPose`)

Drives the robot smoothly to any `(X, Y, angle)` target on the field — moving sideways, forward,
and turning at the same time (*holonomic* control) — and automatically slows down in time using
your robot's weight and motor specs (no PID tuning required). Hold a button in teleop to stay locked
on the spot, or add `.untilAtGoal()` in autonomous so it moves on once it arrives.

```java
// Teleop button hold:
driver.a().whileTrue(chassis.driveToPose(() -> AllianceFlip.flipIfRed(scoringPose)));

// Autonomous sequence with early mechanism pre-raise:
DriveToPoseCommand align = chassis.driveToPose(() -> scoringPose);
Command scoreStep = align.untilAtGoal();
// Raise elevator/arm early once within 0.40 m and 15 deg of the target:
Trigger readyToPreRaise = new Trigger(() -> align.withinTolerance(0.40, Rotation2d.fromDegrees(15)));
```

**Watch in logs:** `/Swerve/DriveToPose/TargetPose`, `/Swerve/DriveToPose/DistanceMeters`, `/Swerve/DriveToPose/AtGoal`.

---

## 3. Shoot While Driving (`ShotSolver` + `aimAtMovingTarget`)

When you shoot while moving, the ball inherits your robot's motion — just like throwing a ball from
a moving car. `ShotSolver` automatically aims ahead of the target (a *virtual target*), accounts for
a shooter mounted off-center swinging sideways when you spin (the `omega x r` lever-arm effect),
and accounts for the brief delay before the ball leaves the shooter. Instead of forcing the driver to
stop below a fixed speed, `isWithinMissRadius(...)` checks whether the shot will actually land inside
your target opening.

```java
ShotSolver hubSolver = new ShotSolver(
    distanceToFlightTimeTable,
    new Translation2d(-0.30, 0.0), // shooter is 30 cm behind the robot's center
    Rotation2d.PI,                 // rear of the robot points at the target
    0.03);                         // 30 ms delay from trigger to ball release

AimAtMovingTargetCommand aim = chassis.aimAtMovingTarget(
    hubSolver, () -> AllianceFlip.flipIfRed(hubTargetMeters), 0.70);

// In your shooter/indexer command:
ShotSolution sol = aim.getLatestSolution();
double rangeMeters = sol.virtualDistanceMeters();
boolean readyToFeed = aim.isWithinMissRadius(0.25); // true if predicted miss < 25 cm
```

**Watch in logs:** `/Swerve/ShotSolver/VirtualTarget`, `/Swerve/ShotSolver/VirtualDistanceMeters`, `/Swerve/ShotSolver/PredictedMissMeters`.

---

## 4. Drive Cleanly Through Narrow Lanes (`corridorAssist`)

When driving through a tight passage (like a trench, bridge, or lane), `corridorAssist` gently
centers the robot in the lane, lines up its heading straight down the passage (forwards or
backwards), and caps speed so you don't clip the walls — while the driver still controls forward
and reverse speed normally.

```java
FieldCorridor blueLeftLane = FieldCorridor.between(
    new Translation2d(4.0, 1.0), new Translation2d(6.0, 1.0),
    0.55,  // half the lane width (m)
    0.45,  // how far outside the lane the assist starts helping (m)
    2.5);  // max speed inside the lane (m/s)
List<FieldCorridor> lanes = List.of(
    blueLeftLane,
    blueLeftLane.mirroredAcrossWidth(fieldWidthMeters),
    blueLeftLane.rotated180(fieldLengthMeters, fieldWidthMeters));

RobotModeTriggers.teleop().whileTrue(chassis.corridorAssist(lanes));
```

**Watch in logs:** `/Swerve/CorridorAssist/Active`, `/Swerve/CorridorAssist/LateralErrorMeters`.

---

## 5. Run a Custom Controller at 100 Hz (`followHighRate`)

Normal WPILib commands run 50 times per second (every 20 ms), but `SwerveChassis` runs its inner
drivetrain loop **100 times per second** (every 10 ms) using fresh 250 Hz wheel and gyro readings.
Use `followHighRate` to plug in your own trajectory or pose controller at 100 Hz (with optional
push-force *feedforward*, `ChassisForces`, which tells the wheels how hard to push ahead of time):

```java
Command follow = chassis.followHighRate(state -> {
  ChassisVelocities speeds = myFollower.calculateSpeeds(state.pose(), state.timestampSeconds());
  ChassisForces forces = ChassisForces.fromPerWheelRobotRelative(fxNewtons, fyNewtons);
  return HighRateChassisController.ControlOutput.of(speeds, forces);
});
```

**Watch in logs:** `/Swerve/LoopTime/ControlStepsPerLoop` (~2 per 20 ms tick), `/Swerve/Chassis/PoseEstimator/OdometrySamplesPerLoop` (~4-5).

---

## 6. Prevent Brownouts & Main-Breaker Trips (`EnergyBudget`)

If every motor pulls max current at once, battery voltage drops (a *brownout*, which reboots the
robot controller) or the 120 A main breaker heats up and trips. `EnergyBudget` tracks total battery
draw and estimated breaker heat, and automatically lowers current limits on less-critical mechanisms
first so your most important mechanisms stay at full power.

```java
// In Chassis config builder:
SwerveChassisConfig.builder()
    .powerDistribution(pdh)
    .mainBreakerRatingAmps(120.0)
    // ...

// Register any OvertureLib mechanism in one line (or via .energyBudget(...) in its Config.builder):
elevator.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical);
intake.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityAuxiliary);

// For custom non-OvertureLib subsystems, register a callback and send CAN updates off the main loop
// using HardwareConfigQueue.enqueue(...):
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

`OvertureLoop` and `SwerveChassis` automatically time each part of the 20 ms loop and raise a
Driver Station warning if the code runs slow (> 20 ms) or if a drive/turn motor gets too hot
(> 80 C by default; change with `motorTempWarnC(...)`).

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

Adds smooth circular stick deadzones (so slight stick drift doesn't creep the robot), bumper and
trigger combos that never conflict with each other (`leftBumperOnly`, `rightBumperOnly`,
`bothBumpers`, `leftTriggerOnly`, `rightTriggerOnly`, `bothTriggers`), rumble commands, and
automatic Driver Station disconnect alerts.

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

Locks the robot to face a fixed field direction or continuously point at a field target while the
driver still drives around freely with the left stick. Uses `HeadingController` computed
automatically from your robot's CAD config (no PID tuning required).

```java
// Snap to 0 deg (alliance-flipped) while holding B:
driver.b().whileTrue(chassis.aimAt(() -> AllianceFlip.flipIfRed(Rotation2d.kZero)));

// Point the front of the robot continuously at a field target:
driver.x().whileTrue(chassis.aimAtPoint(() -> AllianceFlip.flipIfRed(targetMeters)));
```

---

## 18. Keep Tall Mechanisms From Tipping (`centerOfMass` + Mechanism Extension)

When an elevator goes up or a heavy arm swings out, the robot's **center of mass (COM)** rises or
shifts, making it easier to tip during hard stops. Pass a live `centerOfMass` supplier into
`SwerveChassisConfig.Builder` so `DrivetrainDynamics` knows where the weight is right now and
automatically softens acceleration when the robot is tall.

```java
// Return the robot's live center of mass (x, y, z) in meters:
Supplier<Translation3d> liveCom = () -> {
  double t = elevator.getExtensionFraction(); // 0.0 = fully down, 1.0 = fully up
  return new Translation3d(0.0, 0.0, 0.20 + 0.35 * t);
};
// In SwerveChassisConfig.builder():
// .centerOfMass(liveCom)
```

For a folding intake pivot (for example, stowed at `80 deg` and deployed at `4 deg`), use
`pivot.getFractionBetween(80.0, 4.0)` to get a smooth `0.0` -> `1.0` progress value.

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
hard-stop homing (touching a physical stop to zero the encoder), temporarily slower moves via
Dynamic Motion Magic (great for climbing or gently clamping a game piece), and live operator trim
nudges without redeploying code.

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

Runs a `PathPlannerTrajectory`, `PPHolonomicDriveController`, and per-wheel `ChassisForces`
push-force feedforward at **100 Hz** using fresh 250 Hz wheel/gyro readings. Compose mechanism
steps in Java with `Commands.sequence` / `Commands.parallel` (if you rely on PathPlanner GUI
`.auto` files and `NamedCommands.registerCommand(...)`, use `PathPlannerConfig.configure(chassis)`
instead). See [PathPlannerConfig.java](../swerve/examples/PathPlannerConfig.java) and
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
