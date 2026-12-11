# OvertureLib Documentation

Guides, recipes, and architecture references for building a competition FRC robot with OvertureLib.

## Recommended Reading Order

| Guide | Who it is for | What it covers |
| ----- | ------------- | -------------- |
| [Student Quickstart](quickstart/README.md) | New & returning students | Zero-to-driving robot setup: vendordeps, `OverRobot` + `Logging`, `SwerveChassis`, `OverVision`, mechanisms, controllers, LEDs, and pit bring-up checklist |
| [Student Cookbook](cookbook/README.md) | Students building match features | Copy-paste recipes for heading lock, `driveToPose`, `ShotSolver` + turret/hood/flywheel, `corridorAssist`, `SwerveDodge`, dynamic COM anti-tip, 100 Hz control, `EnergyBudget`, `CoastRequest`, SysId, controllers, LEDs, and offline replay |
| [Default Mechanisms](mechanisms/README.md) | Students building robot subsystems | Complete per-mechanism configuration & options reference for `ElevatorMechanism`, `ArmMechanism`, `TurretMechanism` (overlap + dual-encoder CRT), `FlywheelMechanism`, and `RollerMechanism` |
| [Swerve & Path Following](swerve/README.md) | Drivetrain & auto leads | Configuring `SwerveChassisConfig`, IMU mount pose, and wiring PathPlanner or BLine |
| [Vision (`OverVision`)](vision/README.md) | Vision & localization leads | Configuring Limelight and PhotonVision cameras, moving-camera transforms, alliance pipelines, and disabled thermal throttling |
| [Pose Estimator (`SlipAwarePoseEstimator`)](pose-estimator/README.md) | Tuning & debugging | How slip-aware fusion works, reading AdvantageScope logs, and every live `/Tunables` knob |
| [Alliance Flip](alliance-flip/README.md) | Autonomous & targeting | Writing field coordinates once in Blue alliance space and flipping cleanly for Red |
| [Architecture Guide](architecture.md) | Mentors & library maintainers | 20 ms + 100 Hz + 250 Hz loop map, hardware seams, `*Math` purity map, and where to edit what |

Also see the [Domain Glossary](../GLOSSARY.md) for canonical terms and [ADRs](../docs/adr/) for key architectural trade-offs.

## About the Example Files

Files under `documentation/swerve/examples/` and `documentation/vision/examples/` are ready-to-copy
robot templates. They depend on robot-side libraries (PathPlanner, BLine) that OvertureLib
deliberately does not import, so Gradle does not compile them — keep them updated whenever you
change a public library API.
