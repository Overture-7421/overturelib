// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.swerve.CoastRequest;
import com.overture.lib.utils.Logging;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * Shared base subsystem for all default OvertureLib mechanisms ({@link ElevatorMechanism}, {@link
 * ArmMechanism}, {@link TurretMechanism}, {@link FlywheelMechanism}, and {@link RollerMechanism}).
 *
 * <p>Automatically wires batched CAN sensor reads, {@link EnergyBudget} current-limit throttling
 * and live current reporting, disabled neutral-mode {@link CoastRequest} handling, motor
 * over-temperature and disconnection alerts, unified {@link Logging} telemetry, manual voltage
 * overrides, and {@link SysIdRoutine} characterization commands.
 */
public abstract class BaseMechanism extends SubsystemBase implements AutoCloseable {
  /** Immutable resolved motor, profile, current-limit, and energy configuration. */
  protected final MechanismMotorConfig motorConfig;

  /** Hardware seam backing this mechanism's actuators and optional single absolute encoder. */
  protected final MechanismIO io;

  /** Latest per-tick hardware sensor snapshot refreshed at the start of {@link #periodic()}. */
  protected final MechanismIO.Inputs inputs = new MechanismIO.Inputs();

  private final String logPrefix;
  private final DoubleSupplier clockSeconds;
  private final BooleanSupplier enabledSupplier;
  private final MechanismCoastPolicy coastPolicy;
  private final Alert overTempAlert;
  private final SysIdRoutine sysIdRoutine;

  private EnergyBudget registeredEnergyBudget;
  private double activeMinPerMotorAmps;
  private boolean appliedNeutralCoast = false;
  private double lastPeriodicTimestampSec = Double.NaN;
  private boolean overheated = false;

  /**
   * Constructs a {@code BaseMechanism} backed by {@code io} and deterministic clock/enabled
   * suppliers.
   *
   * @param motorConfig resolved mechanism motor configuration
   * @param io hardware or fake mechanism IO seam
   * @param clockSeconds monotonic timestamp supplier in seconds
   * @param enabledSupplier robot-enabled status supplier
   */
  protected BaseMechanism(
      MechanismMotorConfig motorConfig,
      MechanismIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    this.motorConfig = Objects.requireNonNull(motorConfig, "motorConfig");
    this.io = Objects.requireNonNull(io, "io");
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
    this.logPrefix = "/" + motorConfig.name();
    this.coastPolicy = new MechanismCoastPolicy(motorConfig.coastRequest());
    this.activeMinPerMotorAmps = motorConfig.minSupplyCurrentPerMotorAmps();
    this.overTempAlert =
        new Alert(
            "Mechanisms",
            motorConfig.name() + "-OverTemp",
            motorConfig.name()
                + " motor temperature exceeds "
                + motorConfig.tempWarningCelsius()
                + " C",
            Alert.Level.MEDIUM);
    setName(motorConfig.name());
    this.sysIdRoutine = createSysIdRoutine();
    this.io.updateInputs(inputs);
    if (motorConfig.energyBudget() != null) {
      registerWithEnergyBudget(motorConfig.energyBudget(), motorConfig.energyPriority());
    }
  }

  /**
   * Creates the default production clock supplier ({@link Timer#getTimestamp()}).
   *
   * @return live robot clock supplier in seconds
   */
  protected static DoubleSupplier defaultClock() {
    return Timer::getTimestamp;
  }

  /**
   * Creates the default production robot-enabled supplier ({@link RobotState#isEnabled()}).
   *
   * @return live robot-enabled supplier
   */
  protected static BooleanSupplier defaultEnabledSupplier() {
    return RobotState::isEnabled;
  }

  /**
   * Registers this mechanism with {@code budget} at {@code priority} using its configured per-motor
   * minimum supply floor and nominal supply limit. Also enables automatic per-loop supply-current
   * reporting to {@code budget}. Safe to call once; subsequent calls are ignored.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (lower integer = higher priority, protected longer)
   */
  public void registerWithEnergyBudget(EnergyBudget budget, int priority) {
    registerWithEnergyBudget(budget, priority, activeMinPerMotorAmps);
  }

  /**
   * Registers this mechanism with {@code budget} at {@code priority} with an explicit per-motor
   * minimum supply floor, and enables automatic per-loop supply-current reporting.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (lower integer = higher priority)
   * @param minPerMotorAmps minimum per-motor supply current floor during shedding, in amps
   */
  public void registerWithEnergyBudget(EnergyBudget budget, int priority, double minPerMotorAmps) {
    Objects.requireNonNull(budget, "budget");
    if (registeredEnergyBudget != null) {
      return;
    }
    double maxPerMotor = motorConfig.supplyCurrentLimitAmps();
    this.activeMinPerMotorAmps = Math.clamp(Math.max(0.0, minPerMotorAmps), 0.0, maxPerMotor);
    int motors = io.getMotorCount();
    this.registeredEnergyBudget = budget;
    budget.registerConsumer(
        motorConfig.name(),
        priority,
        motors * activeMinPerMotorAmps,
        motors * maxPerMotor,
        this::setSupplyCurrentLimitAmps);
  }

  /**
   * Asynchronously applies a total subsystem supply-current allowance split evenly across all
   * motors in this mechanism, clamped between its configured floor and nominal ceiling.
   *
   * @param totalSubsystemAmps total subsystem supply current allowance, in amps
   */
  public void setSupplyCurrentLimitAmps(double totalSubsystemAmps) {
    if (!Double.isFinite(totalSubsystemAmps)) {
      return;
    }
    int motors = io.getMotorCount();
    double clamped =
        Math.clamp(
            totalSubsystemAmps,
            motors * activeMinPerMotorAmps,
            motors * motorConfig.supplyCurrentLimitAmps());
    io.setSupplyCurrentLimitAmps(clamped);
  }

  /**
   * Sets the disabled-mode neutral coast policy ({@link CoastRequest#ALWAYS_BRAKE}, {@link
   * CoastRequest#AUTOMATIC}, or {@link CoastRequest#ALWAYS_COAST}). Enabled mode always forces the
   * configured active neutral mode.
   *
   * @param request desired disabled coast policy
   */
  public void setCoastRequest(CoastRequest request) {
    coastPolicy.setRequest(request);
  }

  /**
   * Returns the active disabled-mode {@link CoastRequest} policy.
   *
   * @return current coast policy request
   */
  public CoastRequest getCoastRequest() {
    return coastPolicy.getRequest();
  }

  /**
   * Returns {@code true} when this mechanism is currently switched into disabled Coast mode.
   *
   * @return {@code true} if coasting while disabled
   */
  public boolean isCoasting() {
    return appliedNeutralCoast;
  }

  /**
   * Returns the total number of motors managed by this mechanism (leader plus followers).
   *
   * @return motor count
   */
  public int getMotorCount() {
    return io.getMotorCount();
  }

  /**
   * Returns the leader motor's latest measured applied voltage, in volts.
   *
   * @return applied motor voltage in volts
   */
  public double getAppliedVoltage() {
    return inputs.appliedVolts;
  }

  /**
   * Returns the summed live supply current across leader and all follower motors, in amps.
   *
   * @return total supply current in amps
   */
  public double getTotalSupplyCurrentAmps() {
    return inputs.totalSupplyCurrentAmps;
  }

  /**
   * Returns the peak stator current across leader and all follower motors, in amps.
   *
   * @return peak stator current in amps
   */
  public double getMaxStatorCurrentAmps() {
    return inputs.maxStatorCurrentAmps;
  }

  /**
   * Returns the peak motor controller temperature across all motors, in degrees Celsius.
   *
   * @return peak device temperature in C
   */
  public double getMaxTempCelsius() {
    return inputs.maxTempCelsius;
  }

  /**
   * Returns {@code true} when the leader, all followers, and any attached single absolute encoder
   * are responding on CAN.
   *
   * @return {@code true} if all bound devices are connected
   */
  public boolean isConnected() {
    return inputs.leaderConnected
        && inputs.allFollowersConnected
        && inputs.absoluteEncoderConnected;
  }

  /**
   * Returns {@code true} when any motor temperature meets or exceeds the configured warning
   * threshold.
   *
   * @return {@code true} if overheated
   */
  public boolean isOverheated() {
    return overheated;
  }

  /**
   * Commands raw open-loop voltage on the mechanism (followers track automatically).
   *
   * @param volts desired output voltage in volts
   */
  public void setVoltage(double volts) {
    io.setVoltage(Double.isFinite(volts) ? volts : 0.0);
  }

  /** Stops the mechanism by commanding {@code 0.0 V} open-loop output. */
  public void stop() {
    setVoltage(0.0);
  }

  /**
   * Returns a command that continuously applies {@code volts} and commands {@code 0.0 V} on end.
   *
   * @param volts constant voltage output in volts
   * @return voltage command requiring this subsystem
   */
  public Command runVoltage(double volts) {
    return runVoltage(() -> volts);
  }

  /**
   * Returns a command that continuously applies {@code voltsSupplier} and commands {@code 0.0 V} on
   * end.
   *
   * @param voltsSupplier supplier of output voltage in volts
   * @return voltage command requiring this subsystem
   */
  public Command runVoltage(DoubleSupplier voltsSupplier) {
    Objects.requireNonNull(voltsSupplier, "voltsSupplier");
    return run(() -> setVoltage(voltsSupplier.getAsDouble())).finallyDo(this::stop);
  }

  /**
   * Returns a command that continuously holds {@code 0.0 V} open-loop output.
   *
   * @return stop command requiring this subsystem
   */
  public Command stopCommand() {
    return run(this::stop);
  }

  /**
   * Returns a WPILib SysId quasistatic characterization command for this mechanism.
   *
   * @param direction forward or reverse sweep direction
   * @return quasistatic SysId command
   */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }

  /**
   * Returns a WPILib SysId dynamic step characterization command for this mechanism.
   *
   * @param direction forward or reverse step direction
   * @return dynamic SysId command
   */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  /**
   * Returns the logging path prefix for this mechanism (for example {@code "/Elevator"}).
   *
   * @return slash-prefixed telemetry path
   */
  protected final String logPrefix() {
    return logPrefix;
  }

  /**
   * Returns whether SysId should record linear meters/m-s ({@code true}) or angular rotations/rot-s
   * ({@code false}).
   *
   * @return {@code true} for linear mechanisms, {@code false} for angular mechanisms
   */
  protected boolean isLinearSysId() {
    return false;
  }

  /**
   * Hook invoked during {@link #periodic()} after sensor inputs refresh and before telemetry logs.
   *
   * @param dtSeconds elapsed loop period in seconds
   * @param timestampSeconds current monotonic timestamp in seconds
   */
  protected void onPeriodic(double dtSeconds, double timestampSeconds) {}

  /** Hook invoked during {@link #periodic()} to publish mechanism-specific telemetry signals. */
  protected abstract void logMechanismTelemetry();

  @Override
  public void periodic() {
    double now = clockSeconds.getAsDouble();
    double dt =
        MechanismMath.safeDtSeconds(now, lastPeriodicTimestampSec, RobotConstants.kLoopTime);
    lastPeriodicTimestampSec = now;

    io.updateInputs(inputs);
    if (registeredEnergyBudget != null) {
      registeredEnergyBudget.reportCurrentUsage(motorConfig.name(), inputs.totalSupplyCurrentAmps);
    }
    updateCoastState(dt);
    overheated = inputs.maxTempCelsius >= motorConfig.tempWarningCelsius();
    overTempAlert.set(overheated);

    onPeriodic(dt, now);
    logBaseTelemetry();
    logMechanismTelemetry();
  }

  /** Releases alerts, closes hardware IO, and unregisters this subsystem from the scheduler. */
  @Override
  public void close() {
    overTempAlert.close();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }

  /** Evaluates disabled auto-coast transitions and dispatches async neutral-mode updates. */
  private void updateCoastState(double dt) {
    boolean wantCoast =
        coastPolicy.update(enabledSupplier.getAsBoolean(), inputs.velocityMechanismUnitsPerSec, dt);
    if (wantCoast != appliedNeutralCoast) {
      appliedNeutralCoast = wantCoast;
      io.setNeutralCoast(wantCoast);
    }
  }

  /** Logs shared electrical, thermal, coast, and connectivity telemetry for this mechanism. */
  private void logBaseTelemetry() {
    Logging.logDouble(
        logPrefix + "/AppliedVolts", inputs.appliedVolts, "V", Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        logPrefix + "/SupplyCurrentA",
        inputs.totalSupplyCurrentAmps,
        "A",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        logPrefix + "/MaxStatorCurrentA",
        inputs.maxStatorCurrentAmps,
        "A",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        logPrefix + "/MaxTempC", inputs.maxTempCelsius, "C", Logging.Destination.LOG_ONLY);
    Logging.logBoolean(logPrefix + "/Connected", isConnected(), Logging.Destination.LOG_ONLY);
    Logging.logBoolean(logPrefix + "/Coasting", appliedNeutralCoast, Logging.Destination.LOG_ONLY);
  }

  /** Builds a WPILib {@link SysIdRoutine} wired to this mechanism's voltage output and sensors. */
  private SysIdRoutine createSysIdRoutine() {
    return new SysIdRoutine(
        new SysIdRoutine.Config(),
        new SysIdRoutine.Mechanism(
            volts -> setVoltage(volts.in(Volts)),
            log -> {
              var motorLog = log.motor(motorConfig.name()).voltage(Volts.of(inputs.appliedVolts));
              if (isLinearSysId()) {
                motorLog
                    .linearPosition(Meters.of(inputs.positionMechanismUnits))
                    .linearVelocity(MetersPerSecond.of(inputs.velocityMechanismUnitsPerSec));
              } else {
                motorLog
                    .angularPosition(Rotations.of(inputs.positionMechanismUnits))
                    .angularVelocity(RotationsPerSecond.of(inputs.velocityMechanismUnitsPerSec));
              }
            },
            this));
  }
}
