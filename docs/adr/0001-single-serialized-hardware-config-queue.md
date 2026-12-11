# Single robot-wide serialized hardware config queue

All blocking vendor hardware configuration writes (such as current-limit and neutral-mode changes) across the swerve drivetrain and every mechanism serialize through one shared background daemon queue (`HardwareConfigQueue`). Sharing one worker prevents concurrent Phoenix 6 native configurator races and keeps the 20 ms **Overture Loop** unblocked, while keeping **Energy Budget** purely synchronous.

## Considered Options

- **Per-subsystem background executors:** rejected because concurrent Phoenix 6 `apply(...)` calls from drivetrain and mechanism writers race inside the native configurator.
- **Static executor inside `EnergyBudget`:** rejected because unrelated neutral-mode transitions (like **Coast Policy**) had to depend on power budgeting, and it lacked a clean test seam.

## Consequences

- Queued task exceptions are caught and reported to the Driver Station so one failing device write cannot kill the shared worker.
- Tests swap in a synchronous executor via `HardwareConfigQueue.setExecutorForTesting(Runnable::run)` and restore it with `resetExecutor()`.
