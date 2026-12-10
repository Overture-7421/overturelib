# Default Competition Mechanisms (`com.overture.lib.subsystems.mechanisms`)

Ready-to-use TalonFX mechanism subsystems so students can configure and run competition-grade mechanisms in ~15 lines without rewriting Phoenix 6 boilerplate, current-limit callbacks, telemetry, or turret wrap math every season.

## What every mechanism wires automatically

Every default mechanism extends `BaseMechanism` (a WPILib `SubsystemBase`) and automatically provides:

- **Leader + aligned/opposed followers** via `OverTalonFX`, with Driver Station disconnection alerts on every motor and CANcoder.
- **Batched CAN reads** (`BaseStatusSignal.refreshAll`) once per 20 ms tick at tailored update frequencies (fast position/velocity, 50 Hz current/voltage, 4 Hz temperature).
- **`EnergyBudget` + `MechanismCurrentLimiter` integration**: register in one line via `mech.registerWithEnergyBudget(budget, priority)` (or `.energyBudget(budget, priority)` in the config builder). Supply limits are split evenly across all motors, dispatched off the main loop through `HardwareConfigQueue`, and live supply current is reported automatically every tick.
- **Disabled coast policy** (`CoastRequest.ALWAYS_BRAKE`, `AUTOMATIC`, or `ALWAYS_COAST`), always forcing active neutral mode when enabled.
- **Over-temperature alerts**, unified `/<Name>/...` telemetry via `Logging`, manual voltage overrides (`runVoltage`), and built-in `SysIdRoutine` commands (`sysIdQuasistatic`, `sysIdDynamic`).
- **Escape hatch**: `.customizeTalonConfig(cfg -> ...)` lets you adjust any Phoenix 6 setting before it is applied.

## Choosing the right mechanism

| Mechanism | Use it for | Key built-in features |
| --- | --- | --- |
| `ElevatorMechanism` | Elevators, climbers, linear slides | CAD `gearRatio` + `drumRadiusMeters` + `stageMultiplier` -> meters, `Elevator_Static` gravity, soft limits, `getExtensionFraction()` for chassis COM, hard-stop `homeCommand()`, dynamic slow moves |
| `ArmMechanism` | Arms, wrists, intake pivots, shooter hoods | Optional `Arm_Cosine` gravity, fused/remote/startup-seeded `OverCANCoder`, soft limits, `getFractionBetween(...)`, `DynamicMotionMagic` slow moves, `trackShotSolution(...)`, hard-stop `homeCommand()` |
| `TurretMechanism` | Limited overlap turrets, continuous 360 slip-ring turrets | Hysteresis wrap-around, dead-zone reachability, hybrid Motion Magic (> threshold) + velocity-FF `PositionVoltage` tracking, Vernier/CRT dual-CANcoder seeding & slipped-gear fault detection, `ShotSolution` tracking, optional cable-spring FF |
| `FlywheelMechanism` | 1- to N-motor shooters and launchers | Coast neutral mode, zero-speed 0 V coasting (never active-brakes to 0), `VelocityVoltage` or `MotionMagicVelocityVoltage`, wheel surface speed (m/s), live speed trim, `ShotSolution` tracking |
| `RollerMechanism` | Intakes, indexers, kickers, conveyors, grabbers | Voltage and velocity control, `runVoltsWhen(ready, volts)`, debounced `StallDetectionConfig` + `intakeUntilStalled(intakeVolts, holdVolts)` |

---

## 1. Elevator (`ElevatorMechanism`)

```java
public class Elevator extends ElevatorMechanism {
  public Elevator() {
    super(
        Config.builder("Elevator", 20, Chassis.kMechBus)
            .addFollower(21, false)
            .gearRatio(10.0)
            .drumRadiusMeters(0.025)
            // .stageMultiplier(2.0) // uncomment for 2-stage cascade rigging
            .rangeMeters(0.0, 1.45)
            .startingHeightMeters(0.0)
            .toleranceMeters(0.03)
            .pid(32.0, 0.0, 0.4)
            .feedforward(0.12, 1.25, 0.25) // kS, kV, kG (Elevator_Static)
            .motionMagic(2.6, 6.5)         // cruise m/s, accel m/s^2
            .currentLimitsAmps(80.0, 50.0) // stator, supply per motor
            .minSupplyCurrentPerMotorAmps(20.0)
            .build());
  }
}
```

Feed `elevator::getHeightMeters` or `elevator::getExtensionFraction` into `SwerveChassisConfig.Builder.centerOfMass(...)` for automatic anti-tip acceleration limiting, and call `elevator.registerWithEnergyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical)`.

**Watch in logs:** `/Elevator/HeightM`, `/Elevator/TargetM`, `/Elevator/AtTarget`, `/Elevator/Homed`, `/Elevator/SupplyCurrentA`.

---

## 2. Arm, Wrist, Intake Pivot, or Shooter Hood (`ArmMechanism`)

```java
// Gravity-compensated wrist / pivot arm (0 deg = horizontal forward):
ArmMechanism wrist = new ArmMechanism(
    ArmMechanism.Config.builder("Wrist", 22, Chassis.kMechBus)
        .gearRatio(30.0)
        .rangeDegrees(-32.0, 75.0)
        .startingAngleDegrees(0.0)
        .toleranceDegrees(3.0)
        .pid(48.0, 0.0, 0.6)
        .feedforward(0.0, 3.2, 0.20) // Arm_Cosine enabled by default
        .motionMagic(1.2, 4.0)       // mech rps, mech rps^2 (or motionMagicDegrees)
        .currentLimitsAmps(50.0, 35.0)
        .build());

// Gravity-free shooter hood with optional hard-stop homing:
ArmMechanism hood = new ArmMechanism(
    ArmMechanism.Config.builder("Hood", 24, Chassis.kMechBus)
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

Attach a single absolute CANcoder with `.absoluteEncoder(AbsoluteEncoderConfig.fused(canCoderCfg, rotorToSensor, 1.0))` (or `.remote(...)` / `.seedOnStartup(...)`).

**Watch in logs:** `/Wrist/AngleDeg`, `/Wrist/TargetDeg`, `/Wrist/AtTarget`, `/Hood/Homed`.

---

## 3. Turret with Wrap-Around & Dual-Encoder CRT (`TurretMechanism`)

```java
// Optional Vernier / CRT dual-CANcoder setup (e.g. v1 Shelby 100T / 28T / 26T):
CanCoderConfig enc1 = new CanCoderConfig();
enc1.CanCoderId = 24;
enc1.Offset = -0.063;
CanCoderConfig enc2 = new CanCoderConfig();
enc2.CanCoderId = 28;
enc2.Offset = -0.060;

TurretMechanism turret = new TurretMechanism(
    TurretMechanism.Config.builder("Turret", 26, Chassis.kMechBus)
        .gearRatio(50.0)
        .rangeDegrees(-205.0, 205.0)      // or .continuous() for a 360 slip-ring turret
        .wrapHysteresisDegrees(12.0)      // prevents wrap chatter near overlap limits
        .wrapProfileThresholdDegrees(20.0) // MotionMagic for wraps, velocity-FF PositionVoltage on target
        .toleranceDegrees(6.0)
        .pid(68.0, 0.0, 2.0)
        .feedforward(0.0, 4.88)
        .motionMagic(2.2, 14.0)
        .currentLimitsAmps(60.0, 35.0)
        // Optional dual-encoder CRT absolute boot seeding & slipped-gear monitoring:
        .dualEncoders(DualEncoderConfig.of(enc1, enc2, 100.0, 28.0, 26.0))
        .build());

// Shoot-on-the-move tracking in RobotContainer:
turret.setDefaultCommand(
    turret.trackSolution(this::solveHubShot, () -> chassis.getEstimatedPose().getRotation()));
```

`DualEncoderMath` supports arbitrary distinct tooth counts (both `|N1 - N2| == gcd(N1, N2)` like Shelby `28/26` and Katana `28/32`, and general coprime gears like `19/23`), validates at startup that the unique CRT span covers the turret's travel range, fuses both encoders by inverse-variance weighting, and raises a Driver Station alert if the encoder-2 residual exceeds `maxResidualDegrees` (detecting slipped gears or bad magnet offsets).

**Watch in logs:** `/Turret/AngleDeg`, `/Turret/TargetDeg`, `/Turret/Aimed`, `/Turret/TargetReachable`, `/Turret/DualEncoder/Healthy`, `/Turret/DualEncoder/ResidualDeg`.

---

## 4. Flywheel (`FlywheelMechanism`)

```java
FlywheelMechanism flywheel = new FlywheelMechanism(
    FlywheelMechanism.Config.builder("Shooter", 22, Chassis.kMechBus)
        .addFollower(23, false)
        .gearRatio(5.0 / 3.0)
        .idleVelocityRps(18.0)
        .toleranceRps(3.5)
        .pid(1.2, 0.0, 0.0)
        .feedforward(0.0, 0.212)
        .currentLimitsAmps(80.0, 50.0)
        .minSupplyCurrentPerMotorAmps(20.0)
        .build());

Command track = flywheel.trackShotSolution(this::solveHubShot, Ballistics.kFlywheelRps);
```

Commanding `0` RPS or `stop()` automatically applies `0 V` coast so high-inertia wheels never brake violently.

**Watch in logs:** `/Shooter/VelocityRps`, `/Shooter/TargetRps`, `/Shooter/AtTarget`, `/Shooter/SupplyCurrentA`.

---

## 5. Roller / Indexer (`RollerMechanism`)

```java
RollerMechanism indexer = new RollerMechanism(
    RollerMechanism.Config.builder("Indexer", 25, Chassis.kMechBus)
        .neutralMode(NeutralModeValue.Brake)
        .currentLimitsAmps(60.0, 35.0)
        .stallDetection(new StallDetectionConfig(25.0, 5.0, 0.12))
        .build());

Command feed = indexer.runVoltsWhen(() -> isShotReady(), 11.5);
Command grab = indexer.intakeUntilStalled(9.0, 1.2);
```

**Watch in logs:** `/Indexer/VelocityRps`, `/Indexer/TargetVolts`, `/Indexer/Stalled`, `/Indexer/SupplyCurrentA`.
