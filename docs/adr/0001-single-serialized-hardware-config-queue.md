# Single robot-wide serialized hardware config queue

All blocking vendor hardware configuration writes (such as Phoenix 6 current-limit and neutral-mode `apply(...)` calls) across the swerve drivetrain and every robot mechanism are serialized through one dedicated background daemon queue (`HardwareConfigQueue`). Sharing one serialized worker across the whole robot prevents concurrent Phoenix 6 native configuration races and keeps the 20 ms Overture Loop unblocked, while keeping `EnergyBudget` as pure synchronous power-allocation policy.

## Considered Options

- **Per-subsystem background executors** (such as one executor inside `PhoenixDrivetrainIO` and separate executors in mechanisms): rejected because concurrent Phoenix 6 `apply(...)` calls from drivetrain coast/current-limit writes and mechanism current-limit writes race inside the native CTRE configurator.
- **Static executor inside `EnergyBudget`** (`EnergyBudget.executeConfigAsync`): rejected because unrelated hardware transitions like **Coast Policy** neutral-mode switches had to import `EnergyBudget`, the executor had no test seam, and `EnergyBudget.close()` never managed worker lifecycle.

## Consequences

- `EnergyBudget` remains 100% synchronous in-process policy; hardware adapters (`PhoenixDrivetrainIO` and mechanism limiters) enqueue blocking vendor writes through `HardwareConfigQueue.enqueue(...)`.
- Unchecked exceptions in queued tasks are caught and reported via `DriverStationErrors.reportError(...)` so one failing device write cannot kill the shared worker.
- JUnit tests can swap in a synchronous executor via `HardwareConfigQueue.setExecutorForTesting(Runnable::run)` and restore the default worker via `HardwareConfigQueue.resetExecutor()`.
