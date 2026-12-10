# Student Quickstart (Zero to Driving)

This guide walks through setting up a brand-new FRC robot project with OvertureLib from scratch:
installing the library, wiring `OverRobot` + `Logging`, and connecting a swerve drivetrain,
vision, a mechanism, and driver controllers in `RobotContainer`.

## 1. Install the vendor library

In VS Code (`WPILib: Manage Vendor Libraries -> Install new libraries (online)`), install:

- **OvertureLib:** `https://overture-7421.github.io/overturelib/OvertureLib.json`
- **CTRE Phoenix 6** and **PhotonLib** (matching the pinned WPILib 2027 versions in the root
  [README](../../README.md#versions)).

## 2. Extend `OverRobot` and start logging

Extend `OverRobot` instead of `TimedRobot`. `OverRobot.robotPeriodic()` is `final` and runs
`OvertureLoop` automatically every 20 ms (updating `/Tunables`, running `CommandScheduler`, and
flushing drivetrain outputs on the **same** tick with zero one-tick lag).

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

## 3. Build your subsystems

Copy the worked example templates and fill in your robot's CAD measurements and CAN IDs:

1. **Drivetrain:** Copy [documentation/swerve/examples/Chassis.java](../swerve/examples/Chassis.java)
   into your robot project and update `ModuleWiring`, track dimensions, gear ratios, and mass.
2. **Vision:** Copy [documentation/vision/examples/Vision.java](../vision/examples/Vision.java)
   and update each camera's name and `robotToCamera` `Transform3d`.
3. **Mechanisms:** Use `ElevatorMechanism`, `ArmMechanism`, `TurretMechanism`,
   `FlywheelMechanism`, or `RollerMechanism` (see
   [documentation/mechanisms/README.md](../mechanisms/README.md)).

## 4. Wire everything together in `RobotContainer`

```java
package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.gamepads.OverConsole;
import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.subsystems.leds.LedsManager;
import com.overture.lib.subsystems.leds.LedsManager.LedStripRange;
import com.overture.lib.subsystems.leds.effects.StaticEffect;
import com.overture.lib.subsystems.mechanisms.ElevatorMechanism;
import frc.robot.Subsystems.Chassis;
import frc.robot.Subsystems.Vision;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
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
  private final LedsManager leds =
      new LedsManager(0, 40, Map.of("all", new LedStripRange(0, 39)));

  public RobotContainer() {
    // Field-relative driving (alliance-aware).
    double maxSpeedMps = chassis.getMaxModuleSpeed();
    double maxOmegaRadPerSec = 2.0 * Math.PI;
    chassis.setDefaultCommand(
        chassis.driveFieldRelative(
            () -> -driver.getLeftY() * maxSpeedMps,
            () -> -driver.getLeftX() * maxSpeedMps,
            () -> -driver.getRightX() * maxOmegaRadPerSec));

    // Default idle LED color and stowed elevator.
    leds.setDefaultCommand(new StaticEffect(leds, "all", new Color8Bit(0, 80, 255)));
    elevator.setDefaultCommand(elevator.holdMeters(0.0));

    // Example bindings:
    driver.leftBumperOnly().whileTrue(chassis.scaleSpeed(0.45));
    driver.bothBumpers().whileTrue(chassis.holdXMode());
    driver.rightBumperOnly().whileTrue(chassis.dodge(driver.rightBumper()::getAsBoolean, driver));
    operator.button(1).whileTrue(elevator.holdMeters(1.20));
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

## Next steps

- Browse short copy-paste recipes in the [Student Cookbook](../cookbook/README.md).
- Wire PathPlanner or BLine autonomous paths using [Swerve & Path Following](../swerve/README.md).
- Learn how to read pose-estimator logs and live `/Tunables` in the
  [Pose Estimator Guide](../pose-estimator/README.md).
