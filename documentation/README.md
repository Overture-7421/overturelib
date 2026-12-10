# OvertureLib documentation

Guides for using the library from a robot project, with the example code they refer to.

| Guide | What it covers |
| ----- | -------------- |
| [quickstart](quickstart/README.md) | Zero-to-driving student setup: vendordep install, `OverRobot` + `Logging`, and wiring `Chassis`, `Vision`, a mechanism, controllers, and LEDs in `RobotContainer` |
| [cookbook](cookbook/README.md) | Short 3–8 line student recipes for heading hold, `driveToPose`, `ShotSolver`, corridors, dodge, 100 Hz control, breaker budget, controllers, LEDs, characterization, and replay |
| [architecture](architecture.md) | One-page mentor map: how one 20 ms tick runs, hardware seams, math-vs-logic map, and where to edit what |
| [swerve](swerve/README.md) | Building a drivetrain on `SwerveChassis`, wiring IMU hooks, and following paths with PathPlanner or BLine |
| [mechanisms](mechanisms/README.md) | Ready-to-use `ElevatorMechanism`, `ArmMechanism`, `TurretMechanism` (with wrap-around & dual-encoder CRT), `FlywheelMechanism`, and `RollerMechanism` wired to `EnergyBudget`, alerts, logging, and SysId |
| [vision](vision/README.md) | Configuring all Limelight and PhotonVision cameras in one `OverVision` subsystem, plus disabled camera throttling |
| [pose-estimator](pose-estimator/README.md) | Plain-English guide to `SlipAwarePoseEstimator`: how it works, what its logs mean, and every live `/Tunables` knob |
| [alliance-flip](alliance-flip/README.md) | Writing field positions once, in blue coordinates, and getting the red ones from them |

## About the examples

The examples are plain Java files, written the way they would sit in a robot project and
based on Shelby's code ([FRC-Shelby-2026OS](https://github.com/Overture-7421/FRC-Shelby-2026OS)).
Copy them into a robot and change the numbers.

They are not part of the Gradle build. They depend on libraries OvertureLib deliberately
does not, so nothing compiles them when the library changes: if you change an API one of
them uses, update the example with it.
