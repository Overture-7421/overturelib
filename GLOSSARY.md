# OvertureLib

Team 7421's shared FRC robot library covering swerve drivetrain control, slip-aware localization, multi-camera vision, competition mechanisms, power budgeting, and match-loop orchestration.

## Language

### Match Loop

**Over Robot**:
The robot lifecycle base class that runs the **Overture Loop** automatically every period and exposes pre- and post-loop hooks.
_Avoid_: Custom TimedRobot, base robot wrapper

**Overture Loop**:
The single per-period robot cycle that updates live tunables, runs scheduled commands, and flushes pending hardware outputs on the same tick.
_Avoid_: Main loop, periodic helper, flush pipeline

**Post-Flush Hook**:
An end-of-tick action owned by a subsystem and executed by the **Overture Loop** immediately after commands run, eliminating one-tick command lag.
_Avoid_: Late callback, deferred update

**Log Sink**:
The recording seam behind telemetry logging that routes signals to on-robot logs in production and to an in-memory adapter in tests.
_Avoid_: Telemetry wrapper, logger backend

**Hardware Config Queue**:
The single robot-wide serialized background queue for blocking vendor hardware configuration writes, preventing concurrent native races and main-loop stalls.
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
The per-module physical identity of a swerve corner: its display name, motor and encoder IDs, absolute encoder offset, and motor inversions.
_Avoid_: Module config bag, corner settings

**Speed Modifier**:
A per-tick, self-expiring adjustment layered onto the **Chassis** motion intent (such as heading lock, slow mode, or dodge) that automatically clears when its command stops.
_Avoid_: Velocity hook, drive override

**Grip Estimate**:
The live, match-persisted estimate of carpet-to-tire friction coefficient used to bound wheel forces against wheelspin.
_Avoid_: CoF variable, traction constant

**Battery Budget**:
The live estimate of battery internal resistance and available drivetrain current headroom used to prevent brownouts without throttling braking.
_Avoid_: Current cap, power limiter

**Odometry Sampler**:
The background high-rate sampling pipeline that captures latency-compensated wheel and gyro snapshots for chronological pose integration.
_Avoid_: Background thread, polling task

**High-Rate Control Loop**:
The inner swerve control loop owned by the **Chassis** that evaluates active **Speed Modifiers**, **Drive-To-Pose**, and high-rate trajectory callbacks against fresh **Odometry Sampler** snapshots.
_Avoid_: Fast loop, async drive loop

**Breaker Model**:
The thermal integrator estimating main circuit-breaker heat accumulation and cooldown from whole-robot current draw.
_Avoid_: Fuse timer, overload counter

**Energy Budget**:
The whole-robot power coordinator combining fast **Battery Budget** sag limits with **Breaker Model** thermal ceilings to allocate priority-tiered supply current limits across the **Chassis** and **Default Mechanisms**.
_Avoid_: Power manager, finance manager

**Coast Policy**:
The shared disabled-mode neutral state machine used by both the **Chassis** and **Default Mechanisms** to coast resting motors for pit work while restoring active braking immediately on enable.
_Avoid_: Neutral toggle, brake switcher

**Drive-To-Pose**:
The profiled holonomic point-to-point pose controller combining line-of-sight braking, physics-derived heading control, and force feedforward.
_Avoid_: Auto-align command, PID drive

**Corridor Assist**:
The non-requiring driver assist that centers the **Chassis** along a narrow field passage, aligns heading with the passage axis, and caps passage speed.
_Avoid_: Trench assist, tunnel mode

**Shot Solver**:
The shoot-on-the-move solver computing virtual targets, bearing rate and acceleration feedforwards, and physical predicted-miss distance for moving shots.
_Avoid_: Shooter calculator, turret math

**Input Replay**:
The deterministic recording and offline replay pipeline reproducing match pose-estimation behavior in tests from logged sensor snapshots.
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

**Default Mechanisms**:
The ready-to-use competition mechanism subsystems (elevator, arm, turret, flywheel, and roller) wired to **Energy Budget**, **Coast Policy**, telemetry, alerts, and system identification.
_Avoid_: Standard mechanisms, motor wrappers

**Mechanism I/O**:
The hardware seam separating **Default Mechanisms** from physical motor and encoder drivers so every mechanism is unit-testable without desktop vendor natives.
_Avoid_: Motor wrapper, actuator driver

**Dual-Encoder Turret**:
A multi-turn absolute turret setup using two differently geared absolute encoders to solve unwrapped angle on boot and detect slipped gears from encoder disagreement.
_Avoid_: Vernier hack, CRT script
