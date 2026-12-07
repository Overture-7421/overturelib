# OvertureLib

Team 7421's shared FRC robot library covering swerve drivetrain control, slip-aware localization, multi-camera vision, and match-loop orchestration.

## Language

### Match Loop

**Overture Loop**:
The single per-period robot cycle that updates tunables, executes scheduled commands, and flushes pending hardware outputs on the same tick.
_Avoid_: Main loop, periodic helper, flush pipeline

**Post-Flush Hook**:
An end-of-tick action owned by a subsystem and executed by the **Overture Loop** immediately after commands run, eliminating one-tick command lag.
_Avoid_: Late callback, deferred update

**Log Sink**:
The recording seam behind telemetry logging that writes to on-robot signal logs in production and to an in-memory adapter in tests.
_Avoid_: Telemetry wrapper, logger backend

**Tunables**:
The single live-tuning registry synchronized by the **Overture Loop** so dashboard edits and Java state stay in step during testing and matches.
_Avoid_: Tuning helper, dashboard facade, tunable registry wrapper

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
