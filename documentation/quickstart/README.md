# Student Quickstart (Zero to Competition-Ready)

This guide takes a brand-new FRC robot project from zero to a driving, vision-localized,
power-protected robot using OvertureLib's full feature set: `OverRobot`, `Logging`,
`SwerveChassis`, `OverVision`, `Default Mechanisms`, `EnergyBudget`, `OverXboxController`,
`OverConsole`, and `LedsManager`.

## 1. Install Vendor Libraries

In VS Code (`WPILib: Manage Vendor Libraries -> Install new libraries (online)`), install:

- **OvertureLib:** `https://overture-7421.github.io/overturelib/OvertureLib.json`
- **CTRE Phoenix 6** and **PhotonLib** matching the pinned WPILib 2027 versions in the root
  [README](../../README.md#versions).

## 2. Extend `OverRobot` and Start Logging

Extend `OverRobot` instead of `TimedRobot`. `OverRobot.robotPeriodic()` is `final` and runs
`OvertureLoop` automatically every 20 ms:

1. Polls live `/Tunables` dashboard knobs.
2. Runs `CommandScheduler.run()` (subsystems read batched CAN inputs; commands set targets and
   `SpeedModifier`s).
3. Runs post-flush hooks (`SwerveChassis.flushOutputs()`) on the **same** tick (zero one-tick lag).

```java
package frc.robot;

import com.overture.lib.robots.OverRobot;
import com.overture.lib.utils.Logging;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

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
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.util.Color8Bit;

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
    return Commands.none(); // Wire PathPlanner or BLine here; see documentation/swerve/README.md
  }
}
```

## 5. First-Time Pit Bring-Up Checklist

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
