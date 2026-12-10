# OvertureLib

Team 7421's shared FRC robot library covering swerve drivetrain control, slip-aware localization, multi-camera vision, and match-loop orchestration.

## Language

### Match Loop

**Over Robot**:
The `TimedRobot` base class (`OverRobot`) that automatically executes the **Overture Loop** inside a `final` `robotPeriodic()` and exposes `beforeLoop()` / `afterLoop()` hooks so teams never forget loop wiring.
_Avoid_: Custom TimedRobot, base robot wrapper

**Overture Loop**:
The single per-period robot cycle that updates tunables, executes scheduled commands, and flushes pending hardware outputs on the same tick.
_Avoid_: Main loop, periodic helper, flush pipeline

**Post-Flush Hook**:
An end-of-tick action owned by a subsystem and executed by the **Overture Loop** immediately after commands run, eliminating one-tick command lag.
_Avoid_: Late callback, deferred update

**Log Sink**:
The recording seam behind telemetry logging that writes to on-robot signal logs in production and to an in-memory adapter in tests.
_Avoid_: Telemetry wrapper, logger backend

**Hardware Config Queue**:
The single robot-wide serialized background queue for blocking vendor hardware configuration writes (such as current-limit or neutral-mode changes), preventing concurrent native races and main-loop stalls.
_Avoid_: Async config executor, CAN thread pool

### Swerve Drivetrain

**Chassis**:
The four-module swerve drivetrain subsystem responsible for localization, command-facing motion intents, and **Drivetrain I/O** orchestration.
_Avoid_: Drivetrain service, swerve manager

**Drivetrain Dynamics**:
The closed-loop vehicle physics module that filters measured acceleration, adapts the **Grip Estimate** and **Battery Budget**, detects collisions and stalls, and resolves traction- and battery-bounded per-module commands.
_Avoid_: Physics helper, constraint pipeline

**Drivetrain I/O**:
The hardware seam between the **Chassis** and physical or simulated swerve actuators and inertial sensors.
_Avoid_: Hardware layer, HAL wrapper, IO interface

**Module Wiring**:
The per-module physical identity of a swerve corner: its display name, motor and encoder CAN IDs, absolute encoder offset, and motor inversions.
_Avoid_: Module config bag, corner settings

**Speed Modifier**:
A per-tick, self-expiring adjustment layered onto the **Chassis** motion intent (such as heading lock, slow mode, or dodge) that automatically clears when its command stops.
_Avoid_: Velocity hook, drive override

**Grip Estimate**:
The live, match-persisted estimate of carpet-to-tire friction coefficient used to clamp wheel forces against wheelspin.
_Avoid_: CoF variable, traction constant

**Battery Budget**:
The live estimate of battery internal resistance and available drivetrain current headroom used to prevent brownouts without throttling braking.
_Avoid_: Current cap, power limiter

**Odometry Sampler**:
The background 200/250 Hz sampling pipeline (`OdometrySampler` + `OdometryQueue`) that captures latency-compensated wheel and gyro snapshots for chronological pose integration.
_Avoid_: Background thread, polling task

**High-Rate Control Loop**:
The 100 Hz `Notifier` inner swerve loop owned by the **Chassis** control loop that evaluates active **Speed Modifiers**, **Drive-To-Pose**, and high-rate controller callbacks against fresh high-rate odometry.
_Avoid_: Fast loop, async drive loop

**Breaker Model**:
The Miner's-rule thermal integrator (`BreakerModel`) estimating main 120 A circuit-breaker heat accumulation and cooldown from whole-robot current draw.
_Avoid_: Fuse timer, overload counter

**Energy Budget**:
The whole-robot power coordinator (`EnergyBudget`) combining fast **Battery Budget** sag limits with **Breaker Model** thermal ceilings to allocate priority-tiered hardware current limits uniformly across the **Chassis** and **Default Mechanisms**.
_Avoid_: Power manager, finance manager

**Coast Policy**:
The shared disabled-mode neutral state machine (`CoastPolicy`) used by both the **Chassis** and **Default Mechanisms** to switch resting motors to Coast after 0.5 s for pit work while enforcing active Brake immediately on enable.
_Avoid_: Neutral toggle, brake switcher

**Drive-To-Pose**:
The profiled holonomic point-to-point pose controller (`DriveToPoseCommand`) combining PTOS line-of-sight braking, physics-derived heading control, and force feedforward.
_Avoid_: Auto-align command, PID drive

**Corridor Assist**:
The non-requiring driver assist (`CorridorAssistCommand`) that centers the chassis along a year-agnostic `FieldCorridor`, snaps heading along the passage axis, and caps passage speed.
_Avoid_: Trench assist, tunnel mode

**Shot Solver**:
The year-agnostic shoot-on-the-move solver (`ShotSolver`) computing virtual targets, bearing rate/acceleration feedforwards, and physical predicted-miss distance for moving shots.
_Avoid_: Shooter calculator, turret math

**Input Replay**:
The deterministic recording and offline replay pipeline (`InputRecorder` + `ReplayDrivetrainIO`) reproducing match pose-estimation behavior in JUnit from logged sensor snapshots.
_Avoid_: Log simulator, playback runner

### Localization & Vision

**Slip-Aware Pose Estimator**:
The field-pose filter that fuses wheel odometry, gyro heading, kinematic and inertial slip residuals, and delayed **Vision Observations**.
_Avoid_: Odometry wrapper, Kalman service

**Vision Camera**:
The normalized camera seam producing **Vision Observations** from any physical camera vendor or test double.
_Avoid_: Camera source, vision driver

**Vision Observation**:
A timestamped robot-pose measurement from a **Vision Camera**, carrying tag count, distance, span, and ambiguity metadata for covariance shaping and outlier gating.
_Avoid_: Camera frame, AprilTag packet

### Default Mechanisms

**Mechanism I/O**:
The hardware seam (`MechanismIO` / `DualEncoderIO`) separating OvertureLib's ready-to-use competition mechanisms (`ElevatorMechanism`, `ArmMechanism`, `TurretMechanism`, `FlywheelMechanism`, `RollerMechanism`) from Phoenix 6 devices so every mechanism is unit-testable without vendor desktop natives.
_Avoid_: Motor wrapper, actuator driver

**Dual-Encoder Turret**:
A multi-turn absolute turret configuration (`DualEncoderConfig` + `DualEncoderMath`) using two differently geared absolute CANcoders to solve absolute angle over the Chinese Remainder Theorem (Vernier) period at startup and monitor encoder-2 residual for slipped-gear faults.
_Avoid_: Vernier hack, CRT script
