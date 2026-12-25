# Vendor-free declarative configs with Phoenix escape hatches

Declarative configuration types (`SwerveChassisConfig`, `ModuleWiring`, `MechanismBuilder`, and `MechanismMotorConfig`) store only immutable library-owned values rather than mutable Phoenix 6 structs. All CTRE struct construction lives behind **Drivetrain I/O** and **Mechanism I/O**, while `CANBus` and optional customizer callbacks (`customizeTalonConfig`, `customizeDriveMotor`, `customizeTurnMotor`, `customizeCanCoder`) remain available as escape hatches for niche Phoenix Pro settings.

## Considered Options

- **Store prebuilt Phoenix structs on configs:** rejected because mutable vendor structs leaked across hardware seams, required defensive copying, and coupled vendor-free unit tests to CTRE types.
- **Forbid all `com.ctre.*` references on builders:** rejected because teams occasionally need niche Phoenix Pro features (such as Motion Magic Expo or physical limit switches) without waiting for a library release.

## Consequences

- Config tests assert plain immutable values with no CTRE dependency; adapter tests verify Phoenix translation at the I/O boundary.
- Escape-hatch customizers run only inside real Phoenix adapters and are ignored by in-memory and replay adapters.
