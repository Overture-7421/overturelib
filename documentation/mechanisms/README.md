# Default Competition Mechanisms (`com.overture.lib.subsystems.mechanisms`)

OvertureLib ships five ready-to-use TalonFX mechanism subsystems so students can configure and run
competition-grade mechanisms cleanly without rewriting Phoenix 6 boilerplate, current-limit
callbacks, telemetry, alerts, or turret wrap math every season.

Every section below documents **every configuration option, default value, command, and telemetry
key** available for that mechanism type.

## Engineering Terms Used in This Guide

This guide keeps real robotics and control-systems terminology so you learn the exact language used
across FRC, while explaining what each term physically does on the robot:

| Term | What it means on the robot |
| ---- | -------------------------- |
| **Stator current vs. Supply current** | **Stator current** flows inside the motor windings and directly controls output torque and heat — limiting it protects gears, belts, and motor temperature. **Supply current** is pulled from the robot battery through the PDH — limiting it prevents voltage dips (**brownouts**) and keeps the 120 A main breaker from tripping. |
| **PID (`kP`, `kI`, `kD`)** | Closed-loop feedback controller that shrinks the *error* (`target - measured`): `kP` (proportional) pushes harder the farther you are from target; `kI` (integral) slowly adds push to clear steady leftover error (usually `0.0`); `kD` (derivative) damps fast changes in error to prevent overshoot and oscillation. |
| **Feedforward (`kS`, `kV`, `kG`, `kA`)** | Predicts the voltage the motor needs *ahead of time* instead of waiting for error: `kS` overcomes static friction from rest, `kV` sustains steady cruise velocity, `kG` holds weight against gravity, and `kA` accelerates heavy rotational/linear inertia. |
| **Motion Magic (Trapezoidal vs. S-curve Jerk)** | Generates a smooth velocity ramp (accelerate -> cruise -> decelerate) instead of slamming full voltage. Setting a positive **jerk** (rate of change of acceleration) rounds the corners into an **S-curve** for gentler starts and stops on tall elevators or heavy arms. |
| **Dynamic Motion Magic** | Phoenix 6 request that temporarily overrides cruise velocity and acceleration per command (for gentle slow moves) with zero blocking CAN config writes. |
| **Neutral mode (`BRAKE` vs. `COAST`)** | Motor behavior at `0 V`: `NeutralMode.BRAKE` shorts windings to resist movement and hold position; `NeutralMode.COAST` lets the shaft spin freely (essential for high-inertia flywheels and pushing mechanisms by hand in the pit). |
| **FOC (Field-Oriented Control)** | Phoenix Pro motor commutation mode providing higher peak torque and efficiency on Kraken/Falcon motors. |
| **Software limit switches (Soft limits)** | Position bounds enforced inside TalonFX firmware so the motor stops automatically before hitting physical end-stops. |
| **Hard-stop homing & Debounce (dwell)** | Gently driving a mechanism at low open-loop voltage into a physical stop (ignoring soft limits) until speed stays low (and optional stator current stays high) continuously for a **settle/debounce** time, then resetting the encoder to the stop's known position. |
| **Absolute encoder modes (`FUSED`, `REMOTE`, `SEED_ON_STARTUP`)** | An absolute CANcoder remembers shaft angle across power cycles. **Fused** (Phoenix Pro) blends the absolute CANcoder with the fast internal rotor sensor; **Remote** closes the loop directly on CANcoder packets; **Seed on startup** reads the CANcoder once at boot and then uses the internal rotor sensor. |
| **Hysteresis** | Built-in reluctance to switch sides near a boundary. On a 410-degree overlap turret (`-205` to `+205 deg`), hysteresis keeps tiny sensor noise from making the turret flip back and forth across the overlap zone. |
| **Deadband vs. Dead zone** | A **deadband** is a tiny ignore-zone around a target (e.g., `0.20 deg`) that filters sensor jitter so the motor does not buzz. A **dead zone** is an unreachable angular blind spot on a `< 360 deg` turret where the barrel physically cannot point. |
| **Vernier / Chinese Remainder Theorem (CRT) & Residual** | Pairing two absolute CANcoders on gears with *different* tooth counts (e.g., 28T and 26T on a 100T turret ring) so their angle difference stays unique across multiple full turns — giving exact unwrapped angle on boot without homing. **Residual** is how much encoder 2 disagrees with encoder 1; a large residual flags a slipped gear or bad magnet offset. |
| **Stall detection** | Sensing a captured game piece or mechanical jam on a roller when stator current stays high and spin speed stays low for a continuous debounce window — no optical beam-break required. |
| **SysId (Quasistatic & Dynamic)** | Automated safe voltage sweeps that measure real `kS`, `kV`, `kG`, `kA`, and `kP` values. **Quasistatic** ramps slowly (friction and steady speed); **Dynamic** applies a sudden step (inertia and acceleration). |

---

## Choosing the Right Mechanism

| Mechanism | Use it for | Native User Units | Default Neutral / Disabled Coast |
| --------- | ---------- | ----------------- | -------------------------------- |
| [`ElevatorMechanism`](#1-elevator-elevatormechanism) | Elevators, climbers, linear slides | Meters (`m`) | `BRAKE` / `ALWAYS_BRAKE` |
| [`ArmMechanism`](#2-arm-wrist-intake-pivot-or-shooter-hood-armmechanism) | Arms, wrists, intake pivots, shooter hoods | Degrees (`deg`) | `BRAKE` / `ALWAYS_BRAKE` |
| [`TurretMechanism`](#3-turret-turretmechanism) | Overlap turrets, `< 360 deg` turrets, 360 slip-ring turrets | Degrees (`deg`) | `BRAKE` / `ALWAYS_BRAKE` |
| [`FlywheelMechanism`](#4-flywheel-flywheelmechanism) | 1- to N-motor shooters and launchers | Rotations/s (`rps`), RPM, or rim `m/s` | `COAST` / `ALWAYS_COAST` |
| [`RollerMechanism`](#5-roller-intake-or-indexer-rollermechanism) | Intakes, indexers, kickers, conveyors, grabbers | Volts (`V`) or `rps` | `COAST` / `ALWAYS_COAST` |

---

## Shared Options & Features (Every Mechanism)

Every mechanism's `Config.builder(name, leaderCanId, canBus)` inherits `MechanismBuilder`, and
every mechanism subsystem extends `BaseMechanism` (`SubsystemBase`). All five mechanisms get:

- **Batched CAN reads** once per 20 ms tick (`BaseStatusSignal.refreshAll`), with Phoenix 6 bus
  utilization optimized automatically (`PhoenixUtil`).
- **Leader + aligned/opposed followers** with Driver Station disconnect alerts on every motor and
  CANcoder.
- **`EnergyBudget` + `SupplyCurrentPolicy` integration**: splits total subsystem supply allowance
  evenly across all motors with a 2.5 A/motor hysteresis deadband, queues async CAN writes through
  `HardwareConfigQueue`, and reports live supply current every tick.
- **Shared disabled `CoastPolicy`**, overheat alerts, unified `/<Name>/...` telemetry via
  `Logging`, open-loop voltage commands, and built-in `SysIdRoutine` commands.

### Shared Builder Options (`MechanismBuilder`)

| Builder Method | Default | Units | What it configures |
| -------------- | ------- | ----- | ------------------ |
| `addFollower(int canId, boolean opposed)` | none | CAN ID, bool | Adds a follower TalonFX on the same shaft/gearbox (`opposed = true` if facing opposite the leader). Also accepts `addFollower(FollowerConfig.aligned(id))` or `FollowerConfig.opposed(id)`. |
| `inverted(boolean inverted)` | `false` | bool | Flips positive spin direction (`false` = CCW positive, `true` = CW positive). |
| `neutralMode(NeutralMode mode)` | per type | enum | Active 0 V behavior: `NeutralMode.BRAKE` or `NeutralMode.COAST`. |
| `enableFOC(boolean enabled)` | `true` | bool | Enables Phoenix Pro Field-Oriented Control on all control requests. |
| `pid(double kP, double kI, double kD)` | `0, 0, 0` | V/unit, V/(unit*s), V/(unit/s) | Slot 0 closed-loop feedback gains. |
| `feedforward(double kS, double kV)` | `0, 0` | V, V/(unit/s) | Slot 0 static friction and velocity feedforward (turrets, flywheels, rollers, gravity-free hoods). |
| `feedforward(double kS, double kV, double kG)` | `0, 0, 0` | V, V/(unit/s), V | Slot 0 static, velocity, and gravity feedforward (elevators use `Elevator_Static`; arms use `Arm_Cosine`). |
| `kA(double kA)` | `0.0` | V/(unit/s^2) | Slot 0 acceleration feedforward for heavy inertia (from SysId). |
| `motionMagic(double cruise, double accel)` | `0, 0` | unit/s, unit/s^2 | Trapezoidal Motion Magic profile limits (m/s for elevators, mech rps for rotary axes). |
| `motionMagic(double cruise, double accel, double jerk)` | `0, 0, 0` | unit/s, unit/s^2, unit/s^3 | S-curve Motion Magic profile (`jerk = 0` disables jerk limiting). |
| `currentLimitsAmps(double stator, double supply)` | `60 A`, `40 A` | A per motor | Stator (torque/heat) and nominal supply (battery) current limits per motor. |
| `supplyCurrentLowerLimit(double lowerAmps, double lowerTimeSec)` | disabled (`0, 0`) | A, s | Phoenix 6 two-stage supply limit: allows peak `supply` briefly, then steps down to `lowerAmps` after `lowerTimeSec`. |
| `minSupplyCurrentPerMotorAmps(double minAmps)` | `15 A` | A per motor | Guaranteed per-motor supply floor when `EnergyBudget` sheds load. |
| `energyBudget(EnergyBudget budget, int priority)` | `null` | priority tier | Auto-registers with `EnergyBudget` on boot (lower number = higher priority: `kPriorityCritical`, `kPriorityAuxiliary`, `kPriorityDrivetrain`). Also has 3-arg overload with `minPerMotorAmps`. |
| `coastRequest(CoastRequest req)` | per type | enum | Disabled-mode coast policy: `ALWAYS_BRAKE`, `AUTOMATIC` (coasts 0.5 s after stopping while disabled), or `ALWAYS_COAST`. Active mode always restores `neutralMode` on enable. |
| `tempWarningCelsius(double tempC)` | `70 C` | deg C | Motor temperature threshold that raises a Driver Station overheat alert (min `20 C`). |
| `signalUpdateHz(double posHz, double velHz)` | `100 Hz`, `100 Hz` | Hz | CAN publish rates for position and velocity signals (min `4 Hz`). |
| `customizeTalonConfig(Consumer<TalonFXConfiguration> fn)` | `null` | callback | Escape hatch to edit the final Phoenix 6 `TalonFXConfiguration` right before applying (e.g., Motion Magic Expo, closed-loop voltage ramps, hardware limit switches). |

### Shared Runtime Methods & Commands (`BaseMechanism`)

- **Power & Coast:** `registerWithEnergyBudget(budget, priority [, minPerMotorAmps])`, `setSupplyCurrentLimitAmps(totalAmps)`, `setCoastRequest(CoastRequest)`, `getCoastRequest()`, `isCoasting()`.
- **Sensors & Health:** `getMotorCount()`, `getAppliedVoltage()`, `getTotalSupplyCurrentAmps()`, `getMaxStatorCurrentAmps()`, `getMaxTempCelsius()`, `isConnected()`, `isOverheated()`.
- **Open-Loop & SysId:** `setVoltage(volts)`, `stop()`, `runVoltage(volts)`, `runVoltage(DoubleSupplier)`, `stopCommand()`, `sysIdQuasistatic(direction)`, `sysIdDynamic(direction)`.
- **Shared Telemetry (`/<Name>/...`):** `AppliedVolts`, `SupplyCurrentA`, `MaxStatorCurrentA`, `MaxTempC`, `Connected`, `Coasting`.

### Shared Positional Helpers (`PositionalMechanism`, `HomingConfig`, `AbsoluteEncoderConfig`)

`ElevatorMechanism`, `ArmMechanism`, and `TurretMechanism` all extend `PositionalMechanism` and
share:

- **Hard-stop homing (`HomingConfig`):**
  - `HomingConfig.velocitySettled(homingVoltage, velocityThresholdUnitsPerSec, settleTimeSeconds, homedPositionUnits)`
  - Chain `.withMinStatorCurrentAmps(amps)` to require motor torque push alongside low speed so friction does not false-trigger.
  - Chain `.withRequireHomingBeforeClosedLoop(true)` to lock out closed-loop position commands until `homeCommand()` finishes or `resetPosition*` is called.
  - Run with `mech.homeCommand()`, check with `mech.isHomed()`.
- **Single absolute CANcoder (`AbsoluteEncoderConfig`):**
  - `AbsoluteEncoderConfig.fused(canCoderCfg, rotorToSensorRatio, sensorToMechanismRatio)` (Phoenix Pro, highest fidelity).
  - `AbsoluteEncoderConfig.remote(canCoderCfg, sensorToMechanismRatio)` (no Pro license required).
  - `AbsoluteEncoderConfig.seedOnStartup(canCoderCfg, sensorToMechanismRatio)` (seeds internal rotor sensor once at boot).
- **Live match trim:** `addOffsetMeters(delta)` / `addOffsetDegrees(delta)` nudges all future setpoints without redeploying; `clearOffset()` resets trim to `0.0`.

---

## 1. Elevator (`ElevatorMechanism`)

Use for vertical elevators, telescoping climbers, and linear slides. Supply your CAD drum/sprocket
geometry (or direct `rotorRotationsPerMeter`) and command heights directly in **meters**.
`Elevator_Static` gravity compensation is enabled automatically.

### Elevator Builder Options (`ElevatorMechanism.Config.builder(name, leaderCanId, canBus)`)

| Option | Default | Units | What it controls |
| ------ | ------- | ----- | ---------------- |
| `gearRatio(double ratio)` | required* | motor turns / drum turn | Gearbox reduction from motor shaft to drum/sprocket. Pair with `drumRadiusMeters` or `drumDiameterMeters`. |
| `drumRadiusMeters(double r)` / `drumDiameterMeters(double d)` | required* | m | Pitch radius (or pitch diameter) of the rope drum or chain sprocket. |
| `stageMultiplier(double mult)` | `1.0` | ratio | Rigging multiplier: `1.0` for continuous rigging, `2.0` for 2-stage cascade rigging. |
| `rotorRotationsPerMeter(double rotPerM)` | optional* | motor turns / m | Direct alternative to `gearRatio` + `drumRadiusMeters` (ideal for leadscrews or tape-measured ratios). |
| `rangeMeters(double minM, double maxM)` | `[0.0, 1.0]` | m | Safe physical travel bounds; clamps all targets and configures firmware soft limits. |
| `startingHeightMeters(double m)` | `NaN` (keep sensor) | m | Boot sensor seed when no absolute encoder is attached (e.g., `0.0` stowed). |
| `toleranceMeters(double m)` | `0.02` | m | Arrival window for `isAtTarget()`, `isAtHeight(...)`, and `goToMeters(...)`. |
| `softLimitsEnabled(boolean enabled)` | `true` | bool | Enables/disables TalonFX forward and reverse firmware soft limits. |
| `absoluteEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | Optional single absolute CANcoder on the drum/shaft. |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing configuration for `homeCommand()`. |

*\*Must provide either `rotorRotationsPerMeter(...)` or both `gearRatio(...)` and `drumRadiusMeters(...)`/`drumDiameterMeters(...)`.*

### Elevator Commands & Runtime Methods

- **Commands:** `holdMeters(meters)`, `holdMeters(DoubleSupplier)`, `goToMeters(meters)` (finishes on arrival), `homeCommand()`.
- **Direct control:** `setTargetMeters(meters [, arbitraryFFVolts])`, `setTargetMetersSlow(meters, velScale, accelScale)` (non-blocking Dynamic Motion Magic).
- **State & helpers:** `getHeightMeters()`, `getVelocityMetersPerSec()`, `getTargetMeters()`, `getErrorMeters()`, `getExtensionFraction()` (`0.0` to `1.0` — feed into `SwerveChassisConfig.Builder.centerOfMass(...)` for automatic anti-tip!), `isAtTarget()`, `isAtHeight(meters)`, `resetPositionMeters(meters)`, `addOffsetMeters(delta)`, `getOffsetMeters()`, `clearOffset()`.
- **Telemetry (`/<Name>/...`):** `HeightM`, `TargetM`, `VelocityMps`, `AtTarget`, `Homed` (+ shared electrical/health keys).

### Worked Example

```java
ElevatorMechanism elevator = new ElevatorMechanism(
    ElevatorMechanism.Config.builder("Elevator", 20, mechBus)
        .addFollower(21, false)
        .gearRatio(10.0)
        .drumRadiusMeters(0.025)
        // .stageMultiplier(2.0) // uncomment for 2-stage cascade rigging
        .rangeMeters(0.0, 1.45)
        .startingHeightMeters(0.0)
        .toleranceMeters(0.03)
        .pid(32.0, 0.0, 0.4)
        .feedforward(0.12, 1.25, 0.25) // kS, kV, kG (Elevator_Static)
        .motionMagic(2.6, 6.5, 25.0)   // cruise m/s, accel m/s^2, S-curve jerk m/s^3
        .currentLimitsAmps(80.0, 50.0)
        .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical, 20.0)
        .homing(HomingConfig.velocitySettled(-1.5, 0.03, 0.15, 0.0)
            .withMinStatorCurrentAmps(18.0))
        .build());
```

---

## 2. Arm, Wrist, Intake Pivot, or Shooter Hood (`ArmMechanism`)

Use for any single-jointed pivoting mechanism commanded in **degrees**. Enables `Arm_Cosine`
gravity compensation by default (`0 deg` = horizontal forward, `90 deg` = straight up); disable
gravity compensation for lightweight shooter hoods or horizontal pivots.

### Arm Builder Options (`ArmMechanism.Config.builder(name, leaderCanId, canBus)`)

| Option | Default | Units | What it controls |
| ------ | ------- | ----- | ---------------- |
| `gearRatio(double ratio)` | `1.0` | motor turns / arm turn | Total reduction from motor shaft to pivot axle. |
| `rangeDegrees(double minDeg, double maxDeg)` | `[0.0, 90.0]` | deg | Safe angular travel bounds; clamps targets and configures firmware soft limits. |
| `startingAngleDegrees(double deg)` | `NaN` (keep sensor) | deg | Boot sensor seed when no absolute CANcoder is attached. |
| `toleranceDegrees(double deg)` | `2.0` | deg | Arrival window for `isAtTarget()`, `isAtAngleDegrees(...)`, and `goToDegrees(...)`. |
| `gravityCompensation(boolean enabled)` | `true` | bool | `true` uses Phoenix `Arm_Cosine` (`kG * cos(angle)`); set `false` for hoods or horizontal pivots. |
| `motionMagicDegrees(double cruiseDegPerS, double accelDegPerS2)` | `0, 0` | deg/s, deg/s^2 | Degree-native convenience wrapper around `motionMagic(rps, rps^2)`. |
| `softLimitsEnabled(boolean enabled)` | `true` | bool | Enables/disables TalonFX firmware soft limits. |
| `absoluteEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | Optional fused, remote, or startup-seeded CANcoder on the pivot axle. |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing (common for shooter hoods). |

### Arm Commands & Runtime Methods

- **Commands:** `holdDegrees(deg)`, `holdDegrees(DoubleSupplier)`, `holdAngle(Rotation2d)`, `goToDegrees(deg)`, `goToDegreesSlow(deg, velScale, accelScale)`, `goToAngle(Rotation2d)`, `trackShotSolution(solutionSupplier, distanceToDegreesTable)`, `homeCommand()`.
- **Direct control:** `setTargetDegrees(deg [, arbitraryFFVolts])`, `setTargetDegreesSlow(deg, velScale, accelScale)`, `setTargetAngle(Rotation2d)`.
- **State & helpers:** `getAngleDegrees()`, `getAngle()`, `getVelocityDegreesPerSec()`, `getTargetDegrees()`, `getErrorDegrees()`, `getNormalizedPosition()`, `getFractionBetween(startDeg, endDeg)` (works even when `startDeg > endDeg`, e.g., stowed `80 deg` to deployed `4 deg` for dynamic chassis COM), `isAtTarget()`, `isAtAngleDegrees(deg)`, `isAtAngleFor(solution, table)`, `resetPositionDegrees(deg)`, `addOffsetDegrees(delta)`, `getOffsetDegrees()`, `clearOffset()`.
- **Telemetry (`/<Name>/...`):** `AngleDeg`, `TargetDeg`, `VelocityDegPerS`, `AtTarget`, `Homed` (+ shared keys).

### Worked Examples

```java
// Gravity-compensated wrist with a fused absolute CANcoder:
CanCoderConfig wristEnc = new CanCoderConfig();
wristEnc.CanCoderId = 31;
wristEnc.Offset = 0.142;

ArmMechanism wrist = new ArmMechanism(
    ArmMechanism.Config.builder("Wrist", 22, mechBus)
        .gearRatio(30.0)
        .rangeDegrees(-32.0, 75.0)
        .toleranceDegrees(3.0)
        .pid(48.0, 0.0, 0.6)
        .feedforward(0.0, 3.2, 0.20) // Arm_Cosine enabled by default
        .motionMagicDegrees(430.0, 1440.0)
        .absoluteEncoder(AbsoluteEncoderConfig.fused(wristEnc, 30.0, 1.0))
        .currentLimitsAmps(50.0, 35.0)
        .build());

// Gravity-free shooter hood with hard-stop homing lockout:
ArmMechanism hood = new ArmMechanism(
    ArmMechanism.Config.builder("Hood", 24, mechBus)
        .gearRatio(94.9)
        .rangeDegrees(0.0, 36.0)
        .gravityCompensation(false)
        .homing(HomingConfig.velocitySettled(-1.5, 3.0, 0.15, 0.0)
            .withRequireHomingBeforeClosedLoop(true))
        .pid(474.5, 0.0, 0.0)
        .feedforward(0.0, 9.3)
        .motionMagic(2.5, 18.0)
        .build());
```

---

## 3. Turret (`TurretMechanism`)

Use for rotating azimuth turrets (shooter turrets or camera turrets). Supports limited overlap
turrets (e.g., `-205` to `+205 deg`), `< 360 deg` turrets with dead-zone reporting, and continuous
360-degree slip-ring turrets. Uses **hybrid control**: smooth Motion Magic during large wrap-arounds
(`|error| > wrapProfileThresholdDegrees`), switching automatically to velocity-feedforward
`PositionVoltage` when locked onto a moving target.

### Turret Builder Options (`TurretMechanism.Config.builder(name, leaderCanId, canBus)`)

| Option | Default | Units | What it controls |
| ------ | ------- | ----- | ---------------- |
| `gearRatio(double ratio)` | `1.0` | motor turns / turret turn | Total reduction from motor shaft to turret ring. |
| `rangeDegrees(double minDeg, double maxDeg)` | `[-180, 180]` | deg | Bounded travel range with firmware soft limits (supports symmetric or asymmetric overlap and `< 360 deg` dead zones). |
| `continuous()` | off (`false`) | mode | Disables soft limits for 360-degree slip-ring turrets; always takes shortest angular path. |
| `startingAngleDegrees(double deg)` | `NaN` | deg | Boot sensor seed when no single or dual absolute CANcoder is attached. |
| `wrapHysteresisDegrees(double deg)` | `12.0` | deg | Extra angular penalty resisting wrap-branch flips near overlap boundaries so noise never causes chatter. |
| `wrapProfileThresholdDegrees(double deg)` | `20.0` | deg | Error threshold above which Motion Magic takes over from velocity-FF `PositionVoltage`. |
| `targetDeadbandDegrees(double deg)` | `0.20` | deg | Minimum target change required to update the setpoint (filters camera/odometry jitter). |
| `toleranceDegrees(double deg)` | `3.0` | deg | Aiming window for `isAimed()` / `isAtTarget()`. |
| `motionMagicDegrees(double cruiseDegPerS, double accelDegPerS2)` | `0, 0` | deg/s, deg/s^2 | Degree-native convenience wrapper for wrap slew speed and acceleration. |
| `cableSpringCompensation(double fwdZoneDeg, double revZoneDeg, double springVolts)` | disabled (`0, 0, 0`) | deg, deg, V | Adds `+springVolts` past `fwdZoneDeg` and `-springVolts` past `revZoneDeg` to counter stiff drag-chain cables. |
| `singleEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | Single absolute CANcoder (best for `< 360 deg` turrets; mutually exclusive with `dualEncoders`). |
| `dualEncoders(DualEncoderConfig cfg)` | `null` | config | Vernier / CRT dual-CANcoder pair for multi-turn absolute boot angle & live slipped-gear detection (mutually exclusive with `singleEncoder`). |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing for `homeCommand()`. |

### Dual-Encoder Vernier / CRT Options (`DualEncoderConfig`)

`TurretMechanism.Config.build()` validates at startup that the gear pair's unique CRT span
(`uniqueRangeDegrees()`) is at least as wide as `maxAngleDegrees - minAngleDegrees`.

| Method | Default | What it controls |
| ------ | ------- | ---------------- |
| `DualEncoderConfig.of(enc1, enc2, turretTeeth, enc1Teeth, enc2Teeth)` | required | Creates CRT config for arbitrary distinct gear tooth counts (e.g., `100, 28, 26` or coprime `100, 19, 23`). |
| `withMaxResidualDegrees(double deg)` | `20.0 deg` | Largest allowed disagreement between encoder 2 and encoder 1 before flagging a slipped gear or bad offset. |
| `withMaxConsecutiveFaults(int count)` | `5` | Consecutive faulty reads required before latching the Driver Station alert (ignores 1-tick CAN glitches). |
| `withVerifyContinuously(boolean verify)` | `true` | Keeps polling both CANcoders every 20 ms tick to catch mid-match gear slips (`false` = boot-only). |

### Turret Commands & Runtime Methods

- **Commands:** `trackSolution(solutionSupplier, chassisHeadingSupplier)` (ideal default command for shoot-on-the-move), `trackFieldHeading(fieldHeadingSup, omegaRadPerSecSup, chassisHeadingSup)`, `holdDegrees(deg)`, `goToDegrees(deg)`, `holdCenter()` (returns to `0 deg`), `homeCommand()`.
- **Direct control:** `setTargetDegrees(deg)`, `setTargetRobotRelative(Rotation2d [, velRadPerSec])`, `setTargetFieldRelative(fieldHeading, chassisHeading, velRadPerSec)`.
- **State & health:** `getAngleDegrees()`, `getAngle()`, `getFieldMuzzleHeading(chassisHeading)` (pass to `ShotSolution.isWithinMissRadius(...)`), `getVelocityDegreesPerSec()`, `getTargetDegrees()`, `getTargetRateDegreesPerSec()`, `isAimed()`, `isAtTarget()`, `isTargetReachable()`, `isWrapping()`, `isEncoderHealthy()`, `getLastDualEncoderSolution()`, `reseedFromEncoders()`, `resetPositionDegrees(deg)`, `addOffsetDegrees(delta)`, `clearOffset()`.
- **Telemetry (`/<Name>/...`):** `AngleDeg`, `TargetDeg`, `TargetRateDegPerS`, `Aimed`, `TargetReachable`, and (when dual encoders are active) `DualEncoder/Healthy`, `DualEncoder/ResidualDeg` (+ shared keys).

### Worked Example

```java
CanCoderConfig enc1 = new CanCoderConfig();
enc1.CanCoderId = 24;
enc1.Offset = -0.063;
CanCoderConfig enc2 = new CanCoderConfig();
enc2.CanCoderId = 28;
enc2.Offset = -0.060;

TurretMechanism turret = new TurretMechanism(
    TurretMechanism.Config.builder("Turret", 26, mechBus)
        .gearRatio(50.0)
        .rangeDegrees(-205.0, 205.0)
        .wrapHysteresisDegrees(12.0)
        .wrapProfileThresholdDegrees(20.0)
        .targetDeadbandDegrees(0.20)
        .toleranceDegrees(6.0)
        .pid(68.0, 0.0, 2.0)
        .feedforward(0.0, 4.88)
        .motionMagicDegrees(790.0, 5040.0)
        .currentLimitsAmps(60.0, 35.0)
        .dualEncoders(DualEncoderConfig.of(enc1, enc2, 100.0, 28.0, 26.0))
        .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical)
        .build());
```

---

## 4. Flywheel (`FlywheelMechanism`)

Use for 1- to N-motor shooters and launchers. Defaults to `NeutralMode.COAST` and always sends
`0 V` when commanded to `0 RPS` or `stop()` so high-inertia wheels coast down safely instead of
active-braking and stripping belts.

### Flywheel Builder Options (`FlywheelMechanism.Config.builder(name, leaderCanId, canBus)`)

| Option | Default | Units | What it controls |
| ------ | ------- | ----- | ---------------- |
| `gearRatio(double ratio)` | `1.0` | motor turns / wheel turn | Pulley/gear ratio (`< 1.0` geared up for speed, `> 1.0` geared down for torque). |
| `wheelRadiusMeters(double r)` / `wheelDiameterMeters(double d)` | `0.0` (unset) | m | Outer wheel radius/diameter to enable rim surface speed (`getSurfaceSpeedMps`, `setTargetSurfaceSpeedMps`). |
| `idleVelocityRps(double rps)` | `0.0` | rps | Warm standby spin speed held by `idle()` between shots (`0.0` coasts freely). |
| `toleranceRps(double rps)` | `2.0` | rps | Speed window for `isAtTarget()`, `isAtVelocityRps(...)`, `isAtSpeedFor(...)`, and `spinUpToRps(...)`. |
| `useMotionMagicVelocity(boolean enabled)` | `false` | bool | Uses acceleration-ramped `MotionMagicVelocityVoltage` (using `motionMagic(...)` accel) instead of step `VelocityVoltage` to reduce belt slip and current spikes. |

### Flywheel Commands & Runtime Methods

- **Commands:** `holdVelocityRps(rps)`, `holdVelocityRpm(rpm)`, `spinUpToRps(rps)` (finishes once at speed), `trackVelocityRps(DoubleSupplier)`, `trackShotSolution(solutionSupplier, distanceToRpsTable)`, `idle()` (ideal default command).
- **Direct control:** `setTargetVelocityRps(rps [, arbitraryFFVolts])`, `setTargetVelocityRpm(rpm)`, `setTargetSurfaceSpeedMps(mps)`, `stop()`.
- **State & trim:** `getVelocityRps()`, `getVelocityRpm()`, `getSurfaceSpeedMps()`, `getTargetRps()`, `getErrorRps()`, `isAtTarget()`, `isAtVelocityRps(rps)`, `isAtSpeedFor(solution, table)`, `addOffsetRps(delta)`, `clearOffset()`, `getOffsetRps()`.
- **Telemetry (`/<Name>/...`):** `VelocityRps`, `TargetRps`, `AtTarget` (+ shared keys).

### Worked Example

```java
FlywheelMechanism flywheel = new FlywheelMechanism(
    FlywheelMechanism.Config.builder("Shooter", 22, mechBus)
        .addFollower(23, true) // mirrored second motor on the opposite side
        .gearRatio(5.0 / 3.0)
        .wheelDiameterMeters(Units.inchesToMeters(4.0))
        .idleVelocityRps(18.0)
        .toleranceRps(3.5)
        .pid(1.2, 0.0, 0.0)
        .feedforward(0.15, 0.212)
        .currentLimitsAmps(80.0, 50.0)
        .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical, 20.0)
        .build());
```

---

## 5. Roller, Intake, or Indexer (`RollerMechanism`)

Use for intake bars, indexers, hopper feeders, kickers, conveyors, and end-effector grabbers.
Supports both open-loop voltage and closed-loop velocity control, gated feeding (`runVoltsWhen`),
and optional sensorless game-piece detection (`StallDetectionConfig`).

### Roller Builder Options (`RollerMechanism.Config.builder(name, leaderCanId, canBus)`)

| Option | Default | Units | What it controls |
| ------ | ------- | ----- | ---------------- |
| `gearRatio(double ratio)` | `1.0` | motor turns / roller turn | Gear/pulley reduction from motor shaft to roller shaft. |
| `stallDetection(StallDetectionConfig cfg)` | `null` (off) | config | Enables debounced stator-current + low-speed game-piece/jam detection (`isStalled()`, `intakeUntilStalled(...)`). |
| `neutralMode(NeutralMode mode)` | `COAST` | enum | Switch to `NeutralMode.BRAKE` on indexers/grabbers that must stop game pieces crisply. |

### Stall Detection Options (`StallDetectionConfig`)

- `new StallDetectionConfig(statorCurrentThresholdAmps, maxVelocityRps, debounceSeconds)` — triggers `isStalled()` when peak stator current `>= threshold` AND `|velocity| <= maxVelocityRps` continuously for `debounceSeconds`.
- `StallDetectionConfig.currentOnly(statorCurrentThresholdAmps, debounceSeconds)` — triggers on high stator current alone regardless of roller speed.

### Roller Commands & Runtime Methods

- **Commands:** `runVolts(volts)`, `runVolts(DoubleSupplier)`, `runVelocityRps(rps)`, `runVelocityRps(DoubleSupplier)`, `runVoltsWhen(condition, activeVolts [, idleVolts])`, `runVelocityWhen(condition, activeRps, idleRps)`, `intakeUntilStalled(intakeVolts, holdVolts)`, `stopCommand()`.
- **Direct control:** `setVoltage(volts)`, `setVelocityRps(rps)`, `stop()`.
- **State:** `getVelocityRps()`, `getTargetVolts()`, `getTargetVelocityRps()`, `isStalled()`.
- **Telemetry (`/<Name>/...`):** `VelocityRps`, `TargetVolts`, `TargetVelocityRps`, and `Stalled` (when stall detection is configured) (+ shared keys).

### Worked Example

```java
RollerMechanism indexer = new RollerMechanism(
    RollerMechanism.Config.builder("Indexer", 25, mechBus)
        .gearRatio(3.0)
        .neutralMode(NeutralMode.BRAKE)
        .currentLimitsAmps(60.0, 35.0)
        .stallDetection(new StallDetectionConfig(25.0, 5.0, 0.12))
        .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityAuxiliary)
        .build());

Command feedWhenReady = indexer.runVoltsWhen(this::isShotReady, 11.5);
Command grabAndHold = indexer.intakeUntilStalled(9.0, 1.2);
```
