# Keep declarative configs vendor-free while retaining Phoenix escape hatches behind I/O seams

Declarative configuration modules (`SwerveChassisConfig.ResolvedModuleConfig`, `ModuleWiring`, `MechanismBuilder`, and `MechanismMotorConfig`) store and expose only immutable library-owned values (such as library `NeutralMode`, `boolean` inversions, ratios, gains, and current limits) rather than mutable Phoenix 6 structs (`TalonFXConfiguration`, `CanCoderConfig`, `NeutralModeValue`, `InvertedValue`, or `GravityTypeValue`). All Phoenix 6 struct construction lives strictly behind the **Drivetrain I/O** (`PhoenixSwerveModuleIO`) and **Mechanism I/O** (`PhoenixMechanismIO`) adapters, while `CANBus` and optional raw Phoenix customizer hooks (`customizeTalonConfig`, `customizeDriveMotor`, `customizeTurnMotor`, `customizeCanCoder`) remain available as explicit escape hatches for niche Phoenix Pro settings.

## Considered Options

- **Keep prebuilt Phoenix structs on resolved config objects**: rejected because mutable vendor structs leaked across **Drivetrain I/O** and **Mechanism I/O**, forced defensive `.clone()` and manual `copy*` helpers inside config classes, and coupled vendor-free unit tests to Phoenix 6 configuration types.
- **Strictly zero `com.ctre.*` imports on config builders (string CAN bus names and no raw customizer hooks)**: rejected because competition teams occasionally need niche Phoenix Pro settings (such as Motion Magic Expo, closed-loop voltage ramps, or physical limit switches) without waiting for a library release.

## Consequences

- `SwerveChassisConfig` and `MechanismMotorConfig` tests verify plain immutable values without touching Phoenix 6 configuration classes; dedicated Phoenix adapter translation tests verify the CTRE mapping directly at `PhoenixSwerveModuleIO` and `PhoenixMechanismIO`.
- Optional raw customizer callbacks execute only inside the Phoenix adapters when constructing real hardware configurations; in-memory and replay adapters ignore them safely.
