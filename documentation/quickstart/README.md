# Student Quickstart (Zero to Competition-Ready)

This guide takes a brand-new FRC robot project from zero to a driving, vision-localized,
power-protected robot using OvertureLib's full feature set: `OverRobot`, `Logging`,
`SwerveChassis`, `OverVision`, `Default Mechanisms`, `EnergyBudget`, `OverXboxController`,
`OverConsole`, and `LedsManager`.

## 1. Install Vendor Libraries

In VS Code (`WPILib: Manage Vendor Libraries -> Install new libraries (online)`), install:

- **OvertureLib:** `https://overture-7421.github.io/overturelib/OvertureLib.json`
- **CTRE Phoenix 6** and **PhotonLib** matching the pinned WPILib 2026 versions in the root
  [README](../../README.md#versions).

## 2. Extend `OverRobot` and Start Logging

Extend `OverRobot` instead of WPILib's `TimedRobot`. Your robot code runs in a 20 ms loop (50
times per second), and `OverRobot` runs `OvertureLoop` automatically in the right order every tick:

1. Reads any live dashboard sliders under `/Tunables`.
2. Runs `CommandScheduler.run()` (subsystems read sensors; commands pick what the robot should do).
3. Sends the final commands to the drivetrain **on the same 20 ms tick** (no one-tick delay between
   pressing a button and the wheels moving).

```java
package frc.robot;

import com.overture.lib.robots.OverRobot;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends OverRobot {
  private final RobotContainer container;
  private Command autoCommand;

  public Robot() {
    Logging.startLogging(); // starts Phoenix .hoot + WPILib .wpilog
    container = new RobotContainer();
  }

  @Override
  protected void afterLoop() {
    container.updateTelemetry();
  }

  @Override
  public void autonomousInit() {
    autoCommand = container.getAutonomousCommand();
    if (autoCommand != null) {
      CommandScheduler.getInstance().schedule(autoCommand);
    }
  }

  @Override
  public void teleopInit() {
    if (autoCommand != null) {
      autoCommand.cancel();
    }
  }
}
```

## 3. Build Your Subsystems

1. **Drivetrain (`Chassis.java`):** Copy
   [documentation/swerve/examples/Chassis.java](../swerve/examples/Chassis.java) and fill in your
   CAN bus name, Pigeon 2 ID, wheelbase/trackwidth, motor models, gear ratios, wheel diameter,
   mass, center of mass, and per-corner `ModuleWiring` (CAN IDs, offsets, inversions). See
   [Swerve & Path Following](../swerve/README.md) for all `SwerveChassisConfig` options and
   PathPlanner/BLine setup.
2. **Vision (`Vision.java`):** Copy
   [documentation/vision/examples/Vision.java](../vision/examples/Vision.java) and update each
   camera's NetworkTables name and `robotToCamera` `Transform3d` (`+X` forward, `+Y` left, `+Z`
   up). See [Vision](../vision/README.md) for Limelight and PhotonVision options.
3. **Mechanisms:** Pick the matching ready-to-use class (`ElevatorMechanism`, `ArmMechanism`,
   `TurretMechanism`, `FlywheelMechanism`, or `RollerMechanism`) and configure it using the
   per-mechanism tables in [Default Mechanisms](../mechanisms/README.md).

## 4. Wire Everything Together in `RobotContainer`

```java
package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.gamepads.OverConsole;
import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.subsystems.leds.LedsManager;
import com.overture.lib.subsystems.leds.LedsManager.LedStripRange;
import com.overture.lib.subsystems.leds.effects.BlinkEffect;
import com.overture.lib.subsystems.leds.effects.StaticEffect;
import com.overture.lib.subsystems.mechanisms.ElevatorMechanism;
import com.overture.lib.subsystems.mechanisms.RollerMechanism;
import com.overture.lib.subsystems.mechanisms.StallDetectionConfig;
import frc.robot.Subsystems.Chassis;
import frc.robot.Subsystems.Vision;
import java.util.Map;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.util.Color8Bit;

public class RobotContainer {
  private static final CANBus kMechBus = new CANBus("rio");

  private final OverXboxController driver = new OverXboxController(0, 0.12, 0.15);
  private final OverConsole operator = new OverConsole(1);

  private final Chassis chassis = new Chassis();
  private final Vision vision = new Vision(chassis);

  private final ElevatorMechanism elevator =
      new ElevatorMechanism(
          ElevatorMechanism.Config.builder("Elevator", 20, kMechBus)
              .gearRatio(10.0)
              .drumRadiusMeters(0.025)
              .rangeMeters(0.0, 1.45)
              .startingHeightMeters(0.0)
              .pid(32.0, 0.0, 0.4)
              .feedforward(0.12, 1.25, 0.25)
              .motionMagic(2.6, 6.5)
              .currentLimitsAmps(80.0, 50.0)
              .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityCritical, 20.0)
              .build());

  private final RollerMechanism intake =
      new RollerMechanism(
          RollerMechanism.Config.builder("Intake", 25, kMechBus)
              .currentLimitsAmps(60.0, 35.0)
              .stallDetection(new StallDetectionConfig(25.0, 5.0, 0.12))
              .energyBudget(chassis.getEnergyBudget(), EnergyBudget.kPriorityAuxiliary)
              .build());

  private final LedsManager leds =
      new LedsManager(0, 40, Map.of("all", new LedStripRange(0, 39)));

  public RobotContainer() {
    // Field-relative driving (alliance-aware; built-in 100 Hz teleop yaw-rate damping is active).
    double maxSpeedMps = chassis.getMaxModuleSpeed();
    double maxOmegaRadPerSec = 2.0 * Math.PI;
    chassis.setDefaultCommand(
        chassis.driveFieldRelative(
            () -> -driver.getLeftY() * maxSpeedMps,
            () -> -driver.getLeftX() * maxSpeedMps,
            () -> -driver.getRightX() * maxOmegaRadPerSec));

    // Safe defaults: stowed elevator, stopped intake, idle blue LEDs.
    elevator.setDefaultCommand(elevator.holdMeters(0.0));
    intake.setDefaultCommand(intake.stopCommand());
    leds.setDefaultCommand(new StaticEffect(leds, "all", new Color8Bit(0, 80, 255)));

    // Driver bindings (non-conflicting bumper chords):
    driver.leftBumperOnly().whileTrue(chassis.scaleSpeed(0.45));
    driver.bothBumpers().whileTrue(chassis.holdXMode());
    driver.rightBumperOnly().whileTrue(chassis.dodge(driver.rightBumper()::getAsBoolean, driver));

    // Operator bindings:
    operator.button(1).whileTrue(elevator.holdMeters(1.20));
    operator.button(2).whileTrue(intake.intakeUntilStalled(9.0, 1.2));

    // Vision feedback on LEDs:
    new Trigger(() -> vision.getVision().hasAnyTarget())
        .whileTrue(new BlinkEffect(leds, "all", new Color8Bit(0, 255, 0), 0.35));
  }

  public void updateTelemetry() {
    driver.updateTelemetry();
    operator.updateTelemetry();
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
```

## 5. Wire Autonomous Path Following at 100 Hz (PathPlanner or BLine)

OvertureLib does not lock you into one path-following library. Instead, `chassis.followHighRate(...)`
lets you plug in **PathPlanner** or **BLine** so your path-following math runs **100 times per
second** (every 10 ms) using fresh wheel/gyro readings, instead of waiting 20 ms between normal
robot loops. That means tighter corners and faster autonomous routines.

### Option A: PathPlanner (`followHighRate` + `AutoBuilder`)

1. Install the PathPlanner vendordep (`https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib.json`)
   and enter your robot's mass, gear ratio, wheel radius, and module positions in the PathPlanner
   app (`src/main/deploy/pathplanner/settings.json`).
2. Copy [PathPlannerConfig.java](../swerve/examples/PathPlannerConfig.java) next to `Chassis.java`.
3. Use `PathPlannerConfig.followPathHighRate(...)` to follow paths at **100 Hz** (including
   per-wheel push-force feedforward, `ChassisForces`, which tells the motors how hard to accelerate
   ahead of time), or use `PathPlannerConfig.configure(chassis)` if you want GUI `.auto` files with
   `NamedCommands`:

```java
// True 100 Hz PathPlanner trajectory + per-wheel force feedforward via chassis.followHighRate:
PathPlannerPath scorePath = PathPlannerPath.fromPathFile("LeftToScore");
Command highRateAuto = Commands.sequence(
    PathPlannerConfig.followPathHighRate(chassis, scorePath, true),
    elevator.goToMeters(1.20));

// Or standard AutoBuilder (50 Hz outer PID + 100 Hz inner dynamics + per-wheel ChassisForces):
NamedCommands.registerCommand("RaiseElevator", elevator.goToMeters(1.20));
PathPlannerConfig.configure(chassis);
autoChooser = AutoBuilder.buildAutoChooser();
SmartDashboard.putData("Auto Chooser", autoChooser);
```

### Option B: BLine (`followHighRate`)

1. Install the BLine vendordep (`https://bline-metrics.edan-liahovetsky.workers.dev/vendor/BLine-Lib.json`)
   and place your exported paths in `src/main/deploy/autos/paths/<name>.json`.
2. Copy [BLinePaths.java](../swerve/examples/BLinePaths.java) next to `Chassis.java`. Both
   `resetAndFollow(...)` and `follow(...)` execute BLine inside `chassis.followHighRate(...)` at
   **100 Hz** (use `resetAndFollow` on the **first** path only, and `followWithEvents` if a path
   triggers WPILib `CommandScheduler` events):

```java
BLinePaths paths = new BLinePaths(chassis);
autoChooser.setDefaultOption("None", Commands.none());
autoChooser.addOption(
    "Two-Piece Left (100 Hz)",
    Commands.sequence(
        paths.resetAndFollow("LeftPart1"),
        elevator.goToMeters(1.20),
        paths.follow("LeftPart2")));
SmartDashboard.putData("Auto Chooser", autoChooser);
```

See [Swerve & Path Following](../swerve/README.md) for full PathPlanner and BLine details,
`resetPose` vs. `resetOdometry`, and PID tuning notes.

## 6. First-Time Pit Bring-Up Checklist

Run these steps once on a new chassis before driving at full speed:

1. **Zero swerve CANcoders** in Phoenix Tuner X with all four wheels aligned straight forward
   (bevel gears facing the same side), and copy each offset into `ModuleWiring`.
2. **Verify Pigeon 2 mount pose** in Phoenix Tuner X so `OverPigeon` subtracts 3D gravity in the
   right frame.
3. **Check motor polarity at low speed** (driving forward must move `+X`, strafing left `+Y`,
   turning CCW `+omega`; positive elevator voltage must move up).
4. **Measure real tire diameter on carpet** with `chassis.wheelRadiusCharacterization()` (hold for
   2-3 full rotations and copy `/Swerve/Characterization/WheelDiameterInches` into `Chassis.java`).
5. **Characterize mechanisms with SysId** (`sysIdQuasistatic` + `sysIdDynamic`) to populate real
   `kS`, `kV`, `kG`, `kA`, and `kP` gains.
6. **Confirm logs in AdvantageScope:** verify `/Swerve/Chassis/Pose`, `/Vision/HasAnyTarget`,
   `/Energy/BreakerHeat`, and `/<Mechanism>/...` are recording cleanly.

## Next Steps

- Copy-paste match behaviors from the [Student Cookbook](../cookbook/README.md).
- Explore every option on every mechanism in [Default Mechanisms](../mechanisms/README.md).
- Wire PathPlanner or BLine in [Swerve & Path Following](../swerve/README.md).
- Tune localization and read live `/Tunables` in the [Pose Estimator Guide](../pose-estimator/README.md).
