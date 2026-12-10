// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.energy.SupplyCurrentPolicy;
import com.overture.lib.robots.RobotConstants;
import com.overture.lib.subsystems.CoastPolicy;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Shared base WPILib subsystem extended by every ready-to-use OvertureLib mechanism ({@link
 * ElevatorMechanism}, {@link ArmMechanism}, {@link TurretMechanism}, {@link FlywheelMechanism}, and
 * {@link RollerMechanism}).
 *
 * <p>Everything a competition mechanism needs to stay reliable is wired here automatically so
 * students never have to copy-paste it:
 *
 * <ul>
 *   <li><strong>Batched CAN reads:</strong> refreshes all motors and sensors together once every 20
 *       ms tick.
 *   <li><strong>{@link EnergyBudget} power sharing:</strong> dynamically throttles battery
 *       (<em>supply</em>) current limits in priority order during voltage sag or breaker heat, and
 *       reports live motor current draw back to the budget automatically.
 *   <li><strong>Disabled coast policy ({@link CoastRequest}):</strong> optionally lets motors spin
 *       freely while disabled for pit work while always restoring normal Brake/active mode when
 *       enabled.
 *   <li><strong>Health alerts &amp; {@link Logging}:</strong> raises Driver Station alerts if any
 *       motor disconnects or overheats, and logs voltages, currents, temperatures, and positions
 *       under {@code /<Name>/...}.
 *   <li><strong>Built-in SysId &amp; manual voltage override:</strong> provides ready-to-bind
 *       characterization commands and safe open-loop voltage test commands.
 * </ul>
 */
public abstract class BaseMechanism extends SubsystemBase implements AutoCloseable {
  /** Immutable resolved motor, profile, current-limit, and energy settings for this mechanism. */
  protected final MechanismMotorConfig motorConfig;

  /** Hardware seam connecting this subsystem to real TalonFX/CANcoder devices or test fakes. */
  protected final MechanismIO io;

  /** Latest sensor readings refreshed automatically at the start of every {@link #periodic()}. */
  protected final MechanismIO.Inputs inputs = new MechanismIO.Inputs();

  /** Maximum velocity considered stopped for disabled automatic coasting, in mechanism units/s. */
  private static final double kStopVelocityThreshold = 0.05;

  private final String logPrefix;
  private final DoubleSupplier clockSeconds;
  private final BooleanSupplier enabledSupplier;
  private final CoastPolicy coastPolicy;
  private final SupplyCurrentPolicy supplyCurrentPolicy;
  private final Alert overTempAlert;
  private final SysIdRoutine sysIdRoutine;

  private EnergyBudget registeredEnergyBudget;
  private boolean appliedNeutralCoast = false;
  private double lastPeriodicTimestampSec = Double.NaN;
  private boolean overheated = false;

  /**
   * Initializes shared alerts, coast policy, SysId routine, initial sensor snapshot, and optional
   * {@link EnergyBudget} registration.
   *
   * @param motorConfig resolved mechanism motor configuration
   * @param io hardware or in-memory fake mechanism IO
   * @param clockSeconds robot clock supplier in seconds
   * @param enabledSupplier supplier returning {@code true} while the robot is enabled
   */
  protected BaseMechanism(
      MechanismMotorConfig motorConfig,
      MechanismIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier) {
    this(motorConfig, io, clockSeconds, enabledSupplier, Double.NaN);
  }

  /**
   * Initializes shared alerts, coast policy, supply-current policy, SysId routine, optional
   * pre-read startup sensor seed, single initial sensor snapshot, and optional {@link EnergyBudget}
   * registration.
   *
   * @param motorConfig resolved mechanism motor configuration
   * @param io hardware or in-memory fake mechanism IO
   * @param clockSeconds robot clock supplier in seconds
   * @param enabledSupplier supplier returning {@code true} while the robot is enabled
   * @param initialSeedMechanismUnits optional starting sensor position in mechanism units ({@code
   *     NaN} to keep whatever the sensor reports)
   */
  protected BaseMechanism(
      MechanismMotorConfig motorConfig,
      MechanismIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier enabledSupplier,
      double initialSeedMechanismUnits) {
    this.motorConfig = Objects.requireNonNull(motorConfig, "motorConfig");
    this.io = Objects.requireNonNull(io, "io");
    this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
    this.enabledSupplier = Objects.requireNonNull(enabledSupplier, "enabledSupplier");
    this.logPrefix = "/" + motorConfig.name();
    this.coastPolicy = new CoastPolicy(motorConfig.coastRequest());
    this.supplyCurrentPolicy =
        new SupplyCurrentPolicy(
            io.getMotorCount(),
            motorConfig.minSupplyCurrentPerMotorAmps(),
            motorConfig.supplyCurrentLimitAmps(),
            motorConfig.supplyCurrentLimitAmps());
    this.overTempAlert =
        new Alert(
            "Mechanisms",
            motorConfig.name()
                + " motor temperature exceeds "
                + motorConfig.tempWarningCelsius()
                + " C",
            Alert.AlertType.kWarning);
    setName(motorConfig.name());
    this.sysIdRoutine = createSysIdRoutine();
    if (Double.isFinite(initialSeedMechanismUnits)) {
      this.io.setSensorPosition(initialSeedMechanismUnits);
    }
    this.io.updateInputs(inputs);
    if (motorConfig.energyBudget() != null) {
      registerWithEnergyBudget(motorConfig.energyBudget(), motorConfig.energyPriority());
    }
  }

  /**
   * Returns the live robot clock supplier ({@link Timer#getTimestamp()}) used outside unit tests.
   *
   * @return live monotonic clock supplier in seconds
   */
  protected static DoubleSupplier defaultClock() {
    return Timer::getTimestamp;
  }

  /**
   * Returns the live robot-enabled check ({@link RobotState#isEnabled()}) used outside unit tests.
   *
   * @return live robot-enabled supplier
   */
  protected static BooleanSupplier defaultEnabledSupplier() {
    return RobotState::isEnabled;
  }

  /**
   * Connects this mechanism to the robot's whole-robot {@link EnergyBudget} power manager (usually
   * called once in {@code RobotContainer} with {@code chassis.getEnergyBudget()}).
   *
   * <p>Once registered: (1) if the battery voltage sags or the 120 A main breaker heats up, {@link
   * EnergyBudget} automatically lowers this mechanism's battery current limit only after
   * lower-priority mechanisms shed power first, never dropping below its configured minimum floor;
   * and (2) this mechanism reports its live battery current draw every 20 ms tick. Calling this a
   * second time safely does nothing.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier -- smaller numbers are more important and stay at full power
   *     longer (for example, {@link EnergyBudget#kPriorityCritical} for scoring mechanisms, {@link
   *     EnergyBudget#kPriorityAuxiliary} for feeders/pivots, {@link
   *     EnergyBudget#kPriorityDrivetrain} for swerve drive)
   */
  public void registerWithEnergyBudget(EnergyBudget budget, int priority) {
    registerWithEnergyBudget(budget, priority, supplyCurrentPolicy.getMinPerMotorAmps());
  }

  /**
   * Connects this mechanism to {@link EnergyBudget} at {@code priority} while overriding its
   * guaranteed per-motor minimum supply current floor ({@code minPerMotorAmps}). Even under heavy
   * battery sag, the mechanism keeps at least {@code motorCount * minPerMotorAmps} total amps.
   *
   * @param budget robot-wide {@link EnergyBudget} coordinator
   * @param priority priority tier (smaller number = higher priority, protected longer)
   * @param minPerMotorAmps lowest supply current allowed per motor during power shedding, in amps
   */
  public void registerWithEnergyBudget(EnergyBudget budget, int priority, double minPerMotorAmps) {
    Objects.requireNonNull(budget, "budget");
    if (registeredEnergyBudget != null) {
      return;
    }
    supplyCurrentPolicy.setMinPerMotorAmps(minPerMotorAmps);
    this.registeredEnergyBudget = budget;
    budget.registerConsumer(
        motorConfig.name(),
        priority,
        supplyCurrentPolicy.getMinTotalAmps(),
        supplyCurrentPolicy.getMaxTotalAmps(),
        this::setSupplyCurrentLimitAmps);
  }

  /**
   * Updates this mechanism's total battery (<em>supply</em>) current cap in the background,
   * dividing {@code totalSubsystemAmps} evenly across all motors, clamping inside configured
   * per-motor bounds, and applying the shared hysteresis deadband before queuing a non-blocking
   * update across {@link MechanismIO}.
   *
   * @param totalSubsystemAmps total supply current allowance for the whole mechanism, in amps
   */
  public void setSupplyCurrentLimitAmps(double totalSubsystemAmps) {
    supplyCurrentPolicy
        .evaluateTotalAllowanceAmps(totalSubsystemAmps)
        .ifPresent(io::setSupplyCurrentLimitPerMotorAmps);
  }

  /**
   * Changes whether this mechanism switches into free-spinning <em>Coast</em> mode while the robot
   * is disabled (handy for moving arms or elevators by hand in the pit). Whenever the robot is
   * enabled, active control ALWAYS restores the configured neutral mode (typically Brake).
   *
   * @param request {@link CoastRequest#ALWAYS_BRAKE}, {@link CoastRequest#AUTOMATIC}, or {@link
   *     CoastRequest#ALWAYS_COAST}
   */
  public void setCoastRequest(CoastRequest request) {
    coastPolicy.setRequest(request);
  }

  /**
   * Returns the currently active disabled-mode {@link CoastRequest} setting.
   *
   * @return current coast policy preference
   */
  public CoastRequest getCoastRequest() {
    return coastPolicy.getRequest();
  }

  /**
   * Returns {@code true} if the motors are currently switched into disabled Coast mode.
   *
   * @return {@code true} when currently coasting while disabled
   */
  public boolean isCoasting() {
    return appliedNeutralCoast;
  }

  /**
   * Returns how many motors belong to this mechanism (1 leader plus all followers).
   *
   * @return total motor count
   */
  public int getMotorCount() {
    return io.getMotorCount();
  }

  /**
   * Returns the voltage currently being applied to the leader motor, in volts (usually between
   * {@code -12 V} and {@code +12 V}).
   *
   * @return applied motor voltage in volts
   */
  public double getAppliedVoltage() {
    return inputs.appliedVolts;
  }

  /**
   * Returns the combined live <em>supply current</em> (current drawn from the robot battery) across
   * the leader and all follower motors, in amps.
   *
   * @return total battery supply current in amps
   */
  public double getTotalSupplyCurrentAmps() {
    return inputs.totalSupplyCurrentAmps;
  }

  /**
   * Returns the highest live <em>stator current</em> (torque-producing current inside the motor
   * windings) among all motors in this mechanism, in amps. Useful for spotting jams or mechanical
   * binding.
   *
   * @return peak stator current across motors, in amps
   */
  public double getMaxStatorCurrentAmps() {
    return inputs.maxStatorCurrentAmps;
  }

  /**
   * Returns the hottest motor controller temperature in this mechanism, in degrees Celsius.
   *
   * @return peak motor temperature in degrees Celsius
   */
  public double getMaxTempCelsius() {
    return inputs.maxTempCelsius;
  }

  /**
   * Returns {@code true} if the leader motor, every follower motor, and any attached single
   * absolute encoder are all responding normally on the CAN bus.
   *
   * @return {@code true} when all connected CAN devices are online
   */
  public boolean isConnected() {
    return inputs.leaderConnected
        && inputs.allFollowersConnected
        && inputs.absoluteEncoderConnected;
  }

  /**
   * Returns {@code true} if any motor in this mechanism is at or above its configured temperature
   * warning threshold (triggering a Driver Station alert).
   *
   * @return {@code true} if overheated
   */
  public boolean isOverheated() {
    return overheated;
  }

  /**
   * Directly sends raw <em>open-loop</em> voltage (no PID feedback) to the mechanism -- followers
   * mirror automatically. Useful for pit testing, manual joystick jog, or simple rollers.
   *
   * @param volts desired voltage output in volts (invalid/NaN values safely send {@code 0.0 V})
   */
  public void setVoltage(double volts) {
    io.setVoltage(Double.isFinite(volts) ? volts : 0.0);
  }

  /** Stops the mechanism immediately by sending {@code 0.0 V} open-loop output. */
  public void stop() {
    setVoltage(0.0);
  }

  /**
   * Returns a command that holds a constant raw voltage while active (for example, while a button
   * is held) and automatically stops ({@code 0.0 V}) when the command ends or is interrupted.
   *
   * @param volts constant voltage output in volts
   * @return voltage command requiring this subsystem
   */
  public Command runVoltage(double volts) {
    return runVoltage(() -> volts);
  }

  /**
   * Returns a command that continuously applies voltage from {@code voltsSupplier} (for example, a
   * manual joystick axis scaled to volts) and automatically stops ({@code 0.0 V}) when ended.
   *
   * @param voltsSupplier supplier providing desired volts every 20 ms tick
   * @return voltage command requiring this subsystem
   */
  public Command runVoltage(DoubleSupplier voltsSupplier) {
    Objects.requireNonNull(voltsSupplier, "voltsSupplier");
    return run(() -> setVoltage(voltsSupplier.getAsDouble())).finallyDo(this::stop);
  }

  /**
   * Returns a command that continuously holds {@code 0.0 V} open-loop output (commonly used as a
   * default command for rollers or indexers).
   *
   * @return stop command requiring this subsystem
   */
  public Command stopCommand() {
    return run(this::stop);
  }

  /**
   * Returns a WPILib <em>SysId</em> (<em>System Identification</em>) <em>quasistatic</em> test
   * command. Bind to a test-mode button and hold: it ramps motor voltage up very slowly from 0 V so
   * the SysId desktop tool can measure your mechanism's friction ({@code kS}) and steady-speed
   * voltage ({@code kV}, plus {@code kG} on elevators/arms).
   *
   * @param direction {@code kForward} (positive motion) or {@code kReverse} (negative motion)
   * @return quasistatic SysId characterization command
   */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }

  /**
   * Returns a WPILib <em>SysId</em> (<em>System Identification</em>) <em>dynamic</em> test command.
   * Bind to a test-mode button and hold briefly: it applies a sudden step of constant voltage so
   * the SysId tool can measure your mechanism's inertia and acceleration gain ({@code kA}).
   *
   * @param direction {@code kForward} (positive step) or {@code kReverse} (negative step)
   * @return dynamic SysId characterization command
   */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  /**
   * Returns the root telemetry log path for this mechanism (for example {@code "/Elevator"}).
   *
   * @return slash-prefixed AdvantageScope/hoot log path
   */
  protected final String logPrefix() {
    return logPrefix;
  }

  /**
   * Tells SysId whether to log position/velocity in linear meters and m/s ({@code true}, used by
   * {@link ElevatorMechanism}) or angular rotations and rotations/s ({@code false}, used by arms,
   * turrets, flywheels, and rollers).
   *
   * @return {@code true} for linear mechanisms, {@code false} for rotary mechanisms
   */
  protected boolean isLinearSysId() {
    return false;
  }

  /**
   * Subclass hook called automatically inside {@link #periodic()} right after fresh CAN sensor
   * readings arrive and right before telemetry is logged.
   *
   * @param dtSeconds time elapsed since the previous tick, in seconds
   * @param timestampSeconds current robot clock timestamp, in seconds
   */
  protected void onPeriodic(double dtSeconds, double timestampSeconds) {}

  /** Subclass hook called inside {@link #periodic()} to log mechanism-specific signals. */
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

  /** Releases alerts, unregisters from {@link EnergyBudget}, closes hardware, and unregisters. */
  @Override
  public void close() {
    if (registeredEnergyBudget != null) {
      registeredEnergyBudget.unregisterConsumer(motorConfig.name());
      registeredEnergyBudget = null;
    }
    overTempAlert.close();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }

  /** Checks whether disabled coast mode changed and queues an async motor neutral-mode update. */
  private void updateCoastState(double dt) {
    boolean stopped =
        MechanismMath.isMechanismStopped(
            inputs.velocityMechanismUnitsPerSec, kStopVelocityThreshold);
    boolean wantCoast = coastPolicy.update(enabledSupplier.getAsBoolean(), stopped, dt);
    if (wantCoast != appliedNeutralCoast) {
      appliedNeutralCoast = wantCoast;
      io.setNeutralCoast(wantCoast);
    }
  }

  /** Logs electrical voltage, supply/stator currents, temperature, connectivity, and coasting. */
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

  /**
   * Builds the WPILib {@link SysIdRoutine} wired to this mechanism's voltage output and sensors.
   */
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
