# Default Competition Mechanisms (`com.overture.lib.subsystems.mechanisms`)

OvertureLib ships five ready-to-use TalonFX mechanism subsystems so students can configure and run
competition-grade mechanisms cleanly without rewriting Phoenix 6 boilerplate, current-limit
callbacks, telemetry, alerts, or turret wrap math every season.

Every section below documents **every configuration option, default value, command, and telemetry
key** available for that mechanism type.

## Engineering Terms Used in This Guide

This guide keeps the real engineering words used across FRC so you learn them naturally, while
explaining what each one actually does on your robot:

| Term | What it means on the robot |
| ---- | -------------------------- |
| **Stator current vs. Supply current** | **Stator current** flows inside the motor windings and controls how hard the motor twists (torque) and how hot it gets — limiting it protects gears, belts, and motor temperature. **Supply current** is pulled from the robot battery — limiting it stops battery voltage dips (**brownouts**) and keeps the 120 A main breaker from tripping. |
| **PID (`kP`, `kI`, `kD`)** | Automatic feedback loop that shrinks the gap (*error*) between where the mechanism is and where you want it: `kP` pushes harder when farther away; `kI` slowly adds push to fix tiny steady error (usually `0.0`); `kD` acts like a shock absorber to stop bounce and overshoot. |
| **Feedforward (`kS`, `kV`, `kG`, `kA`)** | Predicts the voltage the motor needs *ahead of time* instead of waiting for error: `kS` overcomes sticking friction from rest, `kV` keeps it moving at steady speed, `kG` holds up weight against gravity, and `kA` helps speed up heavy parts. |
| **Motion Magic (Ramp vs. S-curve Jerk)** | Builds a smooth speed ramp (speed up -> cruise -> slow down) instead of slamming full voltage. Adding **jerk** (how fast acceleration changes) rounds off the corners into an **S-curve** so tall elevators or heavy arms start and stop gently. |
| **Dynamic Motion Magic** | Temporarily slows down a single move (for example, lowering gently onto a peg or climbing slowly) without changing your saved motor config. |
| **Neutral mode (`BRAKE` vs. `COAST`)** | What the motor does at `0 V`: `NeutralMode.BRAKE` resists movement so the mechanism stays put; `NeutralMode.COAST` lets it spin freely (important for fast flywheels and moving parts by hand in the pit). |
| **FOC (Field-Oriented Control)** | Phoenix Pro motor mode that gives Kraken and Falcon motors slightly more torque and efficiency. |
| **Software limit switches (Soft limits)** | Position limits stored inside the motor controller so it stops automatically before crashing into physical hard stops. |
| **Hard-stop homing & Debounce** | Gently pushing a mechanism at low voltage into a physical stop until it stops moving (and optionally motor current rises) for a short **debounce** wait time, then resetting the encoder to the stop's known position. |
| **Absolute encoder modes (`FUSED`, `REMOTE`, `SEED_ON_STARTUP`)** | An absolute CANcoder remembers its angle even after power-off. **Fused** (Phoenix Pro) blends the CANcoder with the fast built-in motor sensor; **Remote** runs the loop directly from the CANcoder; **Seed on startup** reads the CANcoder once at boot and then uses the built-in motor sensor. |
| **Hysteresis** | Makes a mechanism slightly stubborn about switching sides near a boundary. On a 410-degree overlap turret (`-205` to `+205 deg`), pointing behind the robot can be reached from either side (`+190 deg` or `-170 deg`) — hysteresis stops tiny sensor noise from making it flip all the way around back and forth. |
| **Deadband vs. Dead zone** | A **deadband** is a tiny ignore-zone around a target (like `0.20 deg`) so sensor noise doesn't make the motor buzz. A **dead zone** is an unreachable blind spot on a `< 360 deg` turret where the barrel physically cannot point. |
| **Vernier / Chinese Remainder Theorem (CRT) & Residual** | Putting two absolute CANcoders on gears with *different* tooth counts (like 28T and 26T on a 100T turret ring) so their angle difference stays unique across multiple full turns — letting the robot know the exact turret angle immediately on power-up without homing. **Residual** is how much encoder 2 disagrees with encoder 1; a big residual warns you that a gear slipped or an offset is off. |
| **Stall detection** | Detects a grabbed game piece or jam on a roller when motor current stays high and spin speed stays low for a short wait time — no beam-break sensor needed. |
| **SysId (Quasistatic & Dynamic)** | Automated safe voltage sweeps that measure real `kS`, `kV`, `kG`, `kA`, and `kP` numbers. **Quasistatic** ramps voltage slowly (measures friction and cruise speed); **Dynamic** applies a quick voltage step (measures weight/inertia). |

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

| Builder Method | Default | Units | What it does |
| -------------- | ------- | ----- | ------------ |
| `addFollower(int canId, boolean opposed)` | none | CAN ID, bool | Adds an extra TalonFX motor bolted to the same shaft/gearbox (`opposed = true` if mounted facing the opposite way). Also accepts `FollowerConfig.aligned(id)` / `FollowerConfig.opposed(id)`. |
| `inverted(boolean inverted)` | `false` | bool | Flips which way counts as positive (`false` = CCW positive, `true` = CW positive). Flip this if positive voltage moves your mechanism backwards. |
| `neutralMode(NeutralMode mode)` | per type | enum | What the motor does at `0 V`: `BRAKE` holds position, `COAST` spins freely. |
| `enableFOC(boolean enabled)` | `true` | bool | Turns Phoenix Pro Field-Oriented Control (extra torque and efficiency) on or off. |
| `pid(double kP, double kI, double kD)` | `0, 0, 0` | V/unit, V/(unit*s), V/(unit/s) | Feedback gains: `kP` pushes harder when far from target, `kI` fixes tiny steady error (usually `0.0`), `kD` damps bounce and overshoot. |
| `feedforward(double kS, double kV)` | `0, 0` | V, V/(unit/s) | Voltage predicted ahead of time for gravity-free mechanisms: `kS` overcomes sticking friction, `kV` keeps steady cruise speed. |
| `feedforward(double kS, double kV, double kG)` | `0, 0, 0` | V, V/(unit/s), V | Same as above, plus `kG` to hold up weight against gravity (constant on elevators, `cos(angle)`-scaled on arms). |
| `kA(double kA)` | `0.0` | V/(unit/s^2) | Extra voltage while speeding up or slowing down heavy parts (measured with SysId; leave `0.0` if uncharacterized). |
| `motionMagic(double cruise, double accel)` | `0, 0` | unit/s, unit/s^2 | Smooth speed ramp: top cruising speed (`cruise`) and how fast it speeds up/slows down (`accel`) so the mechanism moves fast without slamming. |
| `motionMagic(double cruise, double accel, double jerk)` | `0, 0, 0` | unit/s, unit/s^2, unit/s^3 | Extra-smooth S-curve ramp: adding `jerk` softens the start and end of acceleration so tall elevators or heavy arms don't jerk the robot (`0` = standard ramp). |
| `currentLimitsAmps(double stator, double supply)` | `60 A`, `40 A` | A per motor | `stator` caps motor torque/heat (protects gears and belts); `supply` caps battery draw (prevents brownouts). |
| `supplyCurrentLowerLimit(double lowerAmps, double lowerTimeSec)` | disabled (`0, 0`) | A, s | Two-stage battery limit: lets the motor pull full `supply` amps briefly for quick punch, then drops to `lowerAmps` if high draw lasts longer than `lowerTimeSec`. |
| `minSupplyCurrentPerMotorAmps(double minAmps)` | `15 A` | A per motor | Lowest battery current per motor that `EnergyBudget` is ever allowed to trim this mechanism down to when the battery sags or the breaker gets hot. |
| `energyBudget(EnergyBudget budget, int priority)` | `null` | priority tier | Connects to `EnergyBudget` on startup (lower number = more important, protected longer: `kPriorityCritical`, `kPriorityAuxiliary`, `kPriorityDrivetrain`). Also has a 3-arg overload with `minPerMotorAmps`. |
| `coastRequest(CoastRequest req)` | per type | enum | Disabled pit behavior: `ALWAYS_BRAKE`, `AUTOMATIC` (coasts 0.5 s after stopping while disabled so you can move it by hand), or `ALWAYS_COAST`. Always restores `neutralMode` on enable. |
| `tempWarningCelsius(double tempC)` | `70 C` | deg C | Motor temperature that triggers a Driver Station overheat warning (min `20 C`). |
| `signalUpdateHz(double posHz, double velHz)` | `100 Hz`, `100 Hz` | Hz | How many times per second the motor sends position and velocity over CAN (min `4 Hz`). |
| `customizeTalonConfig(Consumer<TalonFXConfiguration> fn)` | `null` | callback | Escape hatch to edit the raw Phoenix 6 `TalonFXConfiguration` right before applying (for niche Pro settings like Motion Magic Expo or hardware limit switches). |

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
| `gearRatio(double ratio)` | required* | motor turns / drum turn | How many motor turns spin the rope drum or chain sprocket once (for example, `10.0` for a 10:1 gearbox). Pair with `drumRadiusMeters` or `drumDiameterMeters`. |
| `drumRadiusMeters(double r)` / `drumDiameterMeters(double d)` | required* | m | Radius (or diameter) of the rope drum or chain sprocket, measured from the shaft center to the middle of the rope/chain (*pitch radius*). |
| `stageMultiplier(double mult)` | `1.0` | ratio | How far the carriage moves per meter of cable pulled: `1.0` for continuous rigging (1 m cable = 1 m lift), `2.0` for a 2-stage cascade elevator (1 m cable = 2 m lift). |
| `rotorRotationsPerMeter(double rotPerM)` | optional* | motor turns / m | Direct alternative to `gearRatio` + `drumRadiusMeters` (great for leadscrews or when you measured rotations per meter with a tape measure). |
| `rangeMeters(double minM, double maxM)` | `[0.0, 1.0]` | m | Safe bottom and top height limits. Clamps all targets inside this range and stops the motor in firmware before hitting the ends. |
| `startingHeightMeters(double m)` | `NaN` (keep sensor) | m | Height the elevator starts at when the robot powers on (for example, `0.0` stowed at the bottom). Ignored if an absolute CANcoder is attached. |
| `toleranceMeters(double m)` | `0.02` | m | How close to the target height counts as "there" for `isAtTarget()`, `isAtHeight(...)`, and `goToMeters(...)`. |
| `softLimitsEnabled(boolean enabled)` | `true` | bool | Turns the motor controller's built-in bottom/top soft limits on or off. |
| `absoluteEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | Optional absolute CANcoder on the drum/shaft so the elevator knows its height immediately on power-up. |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing setup for `homeCommand()` (gently touches the bottom stop and zeros the sensor). |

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
| `gearRatio(double ratio)` | `1.0` | motor turns / arm turn | How many full turns the motor spins for 1 full 360-degree turn of the arm (for example, `30.0` for a 30:1 gearbox). |
| `rangeDegrees(double minDeg, double maxDeg)` | `[0.0, 90.0]` | deg | Safe lowest and highest angles. Clamps all targets inside this range and stops the motor in firmware before crashing into the frame. |
| `startingAngleDegrees(double deg)` | `NaN` (keep sensor) | deg | Angle the arm starts at when the robot turns on (ignored if an absolute CANcoder is attached). |
| `toleranceDegrees(double deg)` | `2.0` | deg | How close to the target angle counts as "there" for `isAtTarget()`, `isAtAngleDegrees(...)`, and `goToDegrees(...)`. |
| `gravityCompensation(boolean enabled)` | `true` | bool | When `true`, scales `kG` by `cos(angle)` (`Arm_Cosine`) so the motor pushes hardest when the arm sticks straight out (`0 deg`) and zero when straight up (`90 deg`). Set `false` for lightweight hoods or horizontal pivots. |
| `motionMagicDegrees(double cruiseDegPerS, double accelDegPerS2)` | `0, 0` | deg/s, deg/s^2 | Same as `motionMagic(...)`, but lets you type degrees/sec instead of rotations/sec. |
| `softLimitsEnabled(boolean enabled)` | `true` | bool | Turns the motor controller's built-in angle soft limits on or off. |
| `absoluteEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | Optional absolute CANcoder on the pivot shaft so the arm knows its angle immediately on power-up. |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing setup for `homeCommand()` (commonly used on shooter hoods). |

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
| `gearRatio(double ratio)` | `1.0` | motor turns / turret turn | How many motor turns spin the turret one full 360-degree circle (for example, `50.0` for 50:1). |
| `rangeDegrees(double minDeg, double maxDeg)` | `[-180, 180]` | deg | Safe left and right angle limits enforced inside the motor so wires can't snap. Works for overlap turrets (like `-205` to `+205 deg`) and `< 360 deg` turrets that have a rear blind spot (*dead zone*). |
| `continuous()` | off (`false`) | mode | For 360-degree slip-ring turrets that can spin forever with no wires to twist: turns off soft limits and always rotates the shortest way. |
| `startingAngleDegrees(double deg)` | `NaN` | deg | Angle the turret starts at when powered on (ignored if a single or dual absolute CANcoder is attached). |
| `wrapHysteresisDegrees(double deg)` | `12.0` | deg | How stubborn the turret is about staying on its current side in the overlap zone (for example, `+190 deg` vs `-170 deg`). Stops tiny sensor noise from making the turret flip all the way around back and forth. |
| `wrapProfileThresholdDegrees(double deg)` | `20.0` | deg | When the turret is farther than this from its target (like during a big 300-degree spin-around), it uses smooth **Motion Magic** so it doesn't overshoot. Once closer than this, it switches to fast direct position tracking with speed feedforward to stay locked on moving targets. |
| `targetDeadbandDegrees(double deg)` | `0.20` | deg | Tiny ignore-zone around the current target: if the target shifts by less than this, the turret ignores it so tiny camera/sensor noise doesn't make the motor buzz. |
| `toleranceDegrees(double deg)` | `3.0` | deg | How close the barrel must point to the target before `isAimed()` returns `true` (safe to shoot). |
| `motionMagicDegrees(double cruiseDegPerS, double accelDegPerS2)` | `0, 0` | deg/s, deg/s^2 | Top wrap speed and acceleration in degrees/sec instead of rotations/sec. |
| `cableSpringCompensation(double fwdZoneDeg, double revZoneDeg, double springVolts)` | disabled (`0, 0, 0`) | deg, deg, V | Adds a small helper push (`+springVolts` past `fwdZoneDeg`, `-springVolts` past `revZoneDeg`) when stiff drag-chain cables try to spring the turret back toward center. |
| `singleEncoder(AbsoluteEncoderConfig cfg)` | `null` | config | One absolute CANcoder (best for `< 360 deg` turrets; cannot be combined with `dualEncoders`). |
| `dualEncoders(DualEncoderConfig cfg)` | `null` | config | Two geared absolute CANcoders (Vernier / CRT) so a multi-turn turret knows its exact angle on power-up without homing and warns you if a gear slips (cannot be combined with `singleEncoder`). |
| `homing(HomingConfig cfg)` | `null` | config | Optional hard-stop homing setup for `homeCommand()`. |

### Dual-Encoder Vernier / CRT Options (`DualEncoderConfig`)

`TurretMechanism.Config.build()` automatically checks at startup that your two gear sizes can
uniquely tell every angle apart across the turret's full travel range (`uniqueRangeDegrees() >= max - min`).

| Method | Default | What it controls |
| ------ | ------- | ---------------- |
| `DualEncoderConfig.of(enc1, enc2, turretTeeth, enc1Teeth, enc2Teeth)` | required | Sets up two absolute CANcoders on gears with different tooth counts (like `28T` and `26T` on a `100T` turret ring) so the robot knows the exact multi-turn angle immediately on power-up. |
| `withMaxResidualDegrees(double deg)` | `20.0 deg` | How far encoder 2 is allowed to disagree with encoder 1 before warning you of a slipped gear or bad magnet offset. |
| `withMaxConsecutiveFaults(int count)` | `5` | How many bad reads in a row must happen before raising a Driver Station warning (ignores single-tick CAN glitches). |
| `withVerifyContinuously(boolean verify)` | `true` | Keeps checking both CANcoders every 20 ms during a match to catch slipped gears live (`false` = check at power-up only). |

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
| `gearRatio(double ratio)` | `1.0` | motor turns / wheel turn | Pulley or gear ratio (`< 1.0` geared up for faster spin, `> 1.0` geared down for more torque). |
| `wheelRadiusMeters(double r)` / `wheelDiameterMeters(double d)` | `0.0` (unset) | m | Shooter wheel size so you can read and command wheel rim speed in meters/sec (`getSurfaceSpeedMps`, `setTargetSurfaceSpeedMps`). |
| `idleVelocityRps(double rps)` | `0.0` | rps | Low standby spin speed held by `idle()` between shots so spin-up is faster (`0.0` coasts freely). |
| `toleranceRps(double rps)` | `2.0` | rps | How close the wheel speed must be to the target before `isAtTarget()` / `isAtSpeedFor(...)` returns `true` (ready to shoot). |
| `useMotionMagicVelocity(boolean enabled)` | `false` | bool | Ramps flywheel speed up smoothly (using your `motionMagic(...)` acceleration) instead of jumping instantly to target speed — reduces belt slip and battery spikes. |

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
        .wheelDiameterMeters(UnitConversions.inchesToMeters(4.0))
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
| `gearRatio(double ratio)` | `1.0` | motor turns / roller turn | Gear or pulley ratio from motor shaft to roller shaft. |
| `stallDetection(StallDetectionConfig cfg)` | `null` (off) | config | Detects a grabbed game piece or jam by watching for high motor current + slow roller speed for a short wait time (`isStalled()`, `intakeUntilStalled(...)`) — no optical sensor needed. |
| `neutralMode(NeutralMode mode)` | `COAST` | enum | Defaults to `COAST`; switch to `NeutralMode.BRAKE` on indexers or grabbers that need to stop game pieces immediately. |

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
