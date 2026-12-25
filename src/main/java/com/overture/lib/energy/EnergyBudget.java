// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.energy;

import com.overture.lib.utils.Logging;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import org.wpilib.util.Alert;

/**
 * Whole-robot thermal breaker and priority-tiered current budget coordinator modeled after 6328's
 * {@code FinanceDepartment}.
 *
 * <p>Combines fast instantaneous voltage-sag budgeting with slow 120 A {@link BreakerModel} thermal
 * headroom into one unified total robot current ceiling. In normal play (breaker heat below 55%),
 * every subsystem runs untouched at 100% nominal limits. When heat or voltage sag rises,
 * lower-priority consumers (such as the drivetrain) smoothly shed current first via quantized,
 * rate-limited hardware limit updates so higher-priority scoring subsystems keep full performance.
 */
public final class EnergyBudget implements AutoCloseable {
  /** Priority tier recommended for scoring/essential mechanisms (protected last). */
  public static final int kPriorityCritical = 1;

  /** Priority tier recommended for intakes and auxiliary mechanisms. */
  public static final int kPriorityAuxiliary = 5;

  /** Priority tier used for the swerve drivetrain (absorbs thermal shedding first). */
  public static final int kPriorityDrivetrain = 10;

  private static final double kBaselineElectronicsAmps = 4.0;
  private static final double kMaxUnconstrainedTotalAmps = 240.0;
  private static final double kQuantizeStepAmps = 10.0;
  private static final double kHardwareUpdateCooldownSeconds = 2.5;

  /** Tracked power consumer registered with {@link EnergyBudget}. */
  private static final class ConsumerEntry {
    final String name;
    final int priority;
    final double minAmps;
    final double maxAmps;
    final DoubleConsumer limitSetter;
    double lastAppliedAmps = Double.NaN;
    double lastUpdateTimestampSec = Double.NEGATIVE_INFINITY;

    /** Constructs a tracked priority consumer entry. */
    ConsumerEntry(
        String name, int priority, double minAmps, double maxAmps, DoubleConsumer limitSetter) {
      this.name = name;
      this.priority = priority;
      this.minAmps = minAmps;
      this.maxAmps = maxAmps;
      this.limitSetter = limitSetter;
    }
  }

  private final BreakerModel breaker;
  private final DoubleSupplier totalCurrentSupplier;
  private final Map<String, Double> reportedCurrents = new LinkedHashMap<>();
  private final List<ConsumerEntry> consumers = new ArrayList<>();
  private final Alert breakerAlert;

  private double lastTotalCurrentAmps = 0.0;
  private double lastThermalBudgetAmps = kMaxUnconstrainedTotalAmps;
  private double lastDrivetrainBudgetAmps = kMaxUnconstrainedTotalAmps;

  /**
   * Creates an {@code EnergyBudget} with a 120 A breaker and fallback subsystem-summed current. Use
   * this when no {@link org.wpilib.hardware.power.PowerDistribution} supplier is attached.
   */
  public EnergyBudget() {
    this(BreakerThermalMath.kDefaultRatingAmps, null);
  }

  /**
   * Creates an {@code EnergyBudget} with a custom breaker rating and optional whole-robot current
   * supplier (such as {@link PowerDistributionCurrentSource}). Created internally by {@code
   * SwerveChassis}; construct directly when testing energy policies in isolation.
   *
   * @param breakerRatingAmps main breaker rating, in amps (typically {@code 120.0})
   * @param totalCurrentSupplier optional supplier returning measured total robot current in amps
   *     (nullable; falls back to drivetrain plus reported mechanism draw when null or NaN)
   */
  public EnergyBudget(double breakerRatingAmps, DoubleSupplier totalCurrentSupplier) {
    this.breaker = new BreakerModel(breakerRatingAmps);
    this.totalCurrentSupplier = totalCurrentSupplier;
    this.breakerAlert =
        new Alert(
            "Power",
            "Main Breaker Thermal",
            "Main breaker thermal load is high; throttling lower-priority current limits",
            Alert.Level.MEDIUM);
  }

  /**
   * Reports the live supply current draw of a non-drivetrain mechanism (such as a shooter or
   * intake) for whole-robot current accounting when no PDH is present. Call once per loop from
   * mechanism subsystems.
   *
   * @param subsystemName unique mechanism identifier (for example {@code "Shooter"})
   * @param supplyCurrentAmps current supply draw in amps (negative or non-finite clamped to 0)
   */
  public void reportCurrentUsage(String subsystemName, double supplyCurrentAmps) {
    Objects.requireNonNull(subsystemName, "subsystemName");
    double clamped = Double.isFinite(supplyCurrentAmps) ? Math.max(0.0, supplyCurrentAmps) : 0.0;
    reportedCurrents.put(subsystemName, clamped);
  }

  /**
   * Registers a subsystem whose hardware current limit may be dynamically throttled in priority
   * order when breaker heat or voltage sag tightens the robot power budget. Use lower {@code
   * priority} integers for more critical subsystems (for example {@link #kPriorityCritical} for a
   * shooter, {@link #kPriorityAuxiliary} for an intake, {@link #kPriorityDrivetrain} for drive).
   *
   * @param name human-readable consumer label
   * @param priority integer priority (lower value = higher priority, protected longer)
   * @param minAmps minimum current allowance floor, in amps
   * @param maxAmps nominal unconstrained current allowance, in amps
   * @param limitSetter callback receiving quantized total current allowance in amps on changes
   */
  public void registerConsumer(
      String name, int priority, double minAmps, double maxAmps, DoubleConsumer limitSetter) {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(limitSetter, "limitSetter");
    double safeMin = Math.max(0.0, minAmps);
    double safeMax = Math.max(safeMin, maxAmps);
    consumers.add(new ConsumerEntry(name, priority, safeMin, safeMax, limitSetter));
    consumers.sort(Comparator.comparingInt(c -> c.priority));
  }

  /**
   * Unregisters a previously registered consumer and clears its reported current entry (called
   * automatically when a mechanism subsystem closes).
   *
   * @param name unique consumer name passed to {@link #registerConsumer}
   */
  public void unregisterConsumer(String name) {
    Objects.requireNonNull(name, "name");
    consumers.removeIf(c -> name.equals(c.name));
    reportedCurrents.remove(name);
  }

  /**
   * Updates breaker thermal state, computes the effective combined sag + thermal drivetrain current
   * budget, applies quantized rate-limited hardware limits to registered consumers, and logs energy
   * telemetry. Called once per control loop by {@code SwerveChassis}.
   *
   * @param sagDrivetrainBudgetAmps fast voltage-sag drivetrain current budget from {@code
   *     BatteryBudget}, in amps
   * @param drivetrainSupplyCurrentAmps measured total drivetrain supply current, in amps
   * @param minDrivetrainBudgetAmps configured drivetrain floor current, in amps
   * @param maxDrivetrainBudgetAmps configured drivetrain nominal ceiling current, in amps
   * @param dtSeconds elapsed loop period, in seconds
   * @param timestampSeconds monotonic timestamp in seconds (for hardware update cooldown)
   * @return effective combined drivetrain supply-current budget for this loop, in amps
   */
  public double update(
      double sagDrivetrainBudgetAmps,
      double drivetrainSupplyCurrentAmps,
      double minDrivetrainBudgetAmps,
      double maxDrivetrainBudgetAmps,
      double dtSeconds,
      double timestampSeconds) {
    double reportedOtherAmps = sumReportedCurrents() + kBaselineElectronicsAmps;
    double driveAmps = Math.max(0.0, drivetrainSupplyCurrentAmps);
    lastTotalCurrentAmps = resolveTotalCurrent(driveAmps + reportedOtherAmps);
    double effectiveOtherAmps =
        Math.max(reportedOtherAmps, Math.max(0.0, lastTotalCurrentAmps - driveAmps));

    double heat = breaker.update(lastTotalCurrentAmps, dtSeconds);
    breakerAlert.set(breaker.isWarning());

    lastThermalBudgetAmps =
        BreakerThermalMath.thermalTotalBudgetAmps(
            heat,
            breaker.getRatingAmps(),
            BreakerModel.kWarningHeat,
            BreakerModel.kCriticalHeat,
            kMaxUnconstrainedTotalAmps);
    double sagTotalBudgetAmps = Math.max(0.0, sagDrivetrainBudgetAmps) + effectiveOtherAmps;
    double effectiveTotalBudgetAmps = Math.min(sagTotalBudgetAmps, lastThermalBudgetAmps);

    double thermalDrivetrainAllowance = effectiveTotalBudgetAmps - effectiveOtherAmps;
    lastDrivetrainBudgetAmps =
        Math.clamp(
            Math.min(sagDrivetrainBudgetAmps, thermalDrivetrainAllowance),
            minDrivetrainBudgetAmps,
            maxDrivetrainBudgetAmps);

    double hardwareAllocatableAmps =
        computeHardwareAllocatableAmps(
            sagDrivetrainBudgetAmps,
            minDrivetrainBudgetAmps,
            maxDrivetrainBudgetAmps,
            lastThermalBudgetAmps);
    dispatchConsumerLimits(hardwareAllocatableAmps, timestampSeconds);
    logTelemetry(heat);
    return lastDrivetrainBudgetAmps;
  }

  /**
   * Computes total allocatable current across registered hardware consumers, keeping all consumers
   * at 100% nominal when cool and unsagged. Transient battery voltage sag sheds non-critical
   * consumers ({@code priority > kPriorityCritical}) down toward their floors while keeping {@link
   * #kPriorityCritical} mechanisms at nominal limits so sag never triggers start/stop shooter
   * pulsing; sustained breaker heat ({@code thermalTotalBudgetAmps}) still enforces the whole-robot
   * thermal ceiling across all tiers.
   */
  private double computeHardwareAllocatableAmps(
      double sagDrivetrainBudgetAmps,
      double minDrivetrainBudgetAmps,
      double maxDrivetrainBudgetAmps,
      double thermalTotalBudgetAmps) {
    double sumCriticalMax = 0.0;
    double sumNonCriticalMin = 0.0;
    double sumMax = 0.0;
    for (ConsumerEntry c : consumers) {
      sumMax += c.maxAmps;
      if (c.priority <= kPriorityCritical) {
        sumCriticalMax += c.maxAmps;
      } else {
        sumNonCriticalMin += c.minAmps;
      }
    }
    double thermalNet =
        Double.isFinite(thermalTotalBudgetAmps)
            ? Math.max(0.0, thermalTotalBudgetAmps - kBaselineElectronicsAmps)
            : sumMax;
    double sagSpan = maxDrivetrainBudgetAmps - minDrivetrainBudgetAmps;
    double sagFraction =
        sagSpan > 1e-6
            ? Math.clamp((sagDrivetrainBudgetAmps - minDrivetrainBudgetAmps) / sagSpan, 0.0, 1.0)
            : 1.0;
    double sagFloor = sumCriticalMax + sumNonCriticalMin;
    double sagCap = sagFloor + sagFraction * Math.max(0.0, sumMax - sagFloor);
    return Math.min(sumMax, Math.min(thermalNet, sagCap));
  }

  /**
   * Returns the underlying thermal {@link BreakerModel}. Use this to inspect live breaker heat or
   * warning/critical flags.
   *
   * @return main breaker thermal model
   */
  public BreakerModel getBreakerModel() {
    return breaker;
  }

  /**
   * Returns the latest measured or estimated total robot current draw, in amps. Use this in
   * dashboards or tests verifying whole-robot current accounting.
   *
   * @return total robot current draw, in amps
   */
  public double getLastTotalCurrentAmps() {
    return lastTotalCurrentAmps;
  }

  /**
   * Returns the latest combined drivetrain supply-current allowance (amps) after both voltage-sag
   * and thermal-breaker constraints.
   *
   * @return effective drivetrain supply-current budget, in amps
   */
  public double getLastDrivetrainBudgetAmps() {
    return lastDrivetrainBudgetAmps;
  }

  /** Releases the underlying Driver Station thermal breaker alert resource. */
  @Override
  public void close() {
    breakerAlert.close();
  }

  /** Sums all non-drivetrain mechanism currents reported via {@link #reportCurrentUsage}. */
  private double sumReportedCurrents() {
    double sum = 0.0;
    for (double amps : reportedCurrents.values()) {
      sum += amps;
    }
    return sum;
  }

  /** Prefers live PDH total current when finite and positive, falling back to summed estimates. */
  private double resolveTotalCurrent(double estimatedTotalAmps) {
    if (totalCurrentSupplier != null) {
      double measured = totalCurrentSupplier.getAsDouble();
      if (Double.isFinite(measured) && measured > 0.0) {
        return measured;
      }
    }
    return estimatedTotalAmps;
  }

  /** Allocates available total current by priority and fires quantized rate-limited callbacks. */
  private void dispatchConsumerLimits(double effectiveTotalBudgetAmps, double nowSec) {
    int count = consumers.size();
    if (count == 0) {
      return;
    }
    double[] mins = new double[count];
    double[] maxs = new double[count];
    for (int i = 0; i < count; i++) {
      mins[i] = consumers.get(i).minAmps;
      maxs[i] = consumers.get(i).maxAmps;
    }
    double[] grants =
        CurrentBudgetMath.allocateByPriority(Math.max(0.0, effectiveTotalBudgetAmps), mins, maxs);
    for (int i = 0; i < count; i++) {
      applyQuantizedLimit(consumers.get(i), grants[i], nowSec);
    }
  }

  /**
   * Sends a quantized limit update to {@code entry} only when its 10 A bucket changes past
   * cooldown.
   */
  private static void applyQuantizedLimit(ConsumerEntry entry, double grantAmps, double nowSec) {
    double quantized =
        CurrentBudgetMath.quantizeLimitAmps(
            grantAmps, kQuantizeStepAmps, entry.minAmps, entry.maxAmps);
    if (!Double.isFinite(entry.lastAppliedAmps)) {
      entry.lastAppliedAmps = quantized;
      if (quantized < entry.maxAmps - 1e-6) {
        entry.lastUpdateTimestampSec = nowSec;
        entry.limitSetter.accept(quantized);
      }
      return;
    }
    if (Math.abs(quantized - entry.lastAppliedAmps) >= kQuantizeStepAmps - 1e-6
        && (nowSec - entry.lastUpdateTimestampSec) >= kHardwareUpdateCooldownSeconds) {
      entry.lastAppliedAmps = quantized;
      entry.lastUpdateTimestampSec = nowSec;
      entry.limitSetter.accept(quantized);
    }
  }

  /** Logs whole-robot current, breaker heat, and thermal/drivetrain current ceilings. */
  private void logTelemetry(double heat) {
    Logging.logDouble("/Energy/TotalCurrentA", lastTotalCurrentAmps, "A", Logging.Destination.BOTH);
    Logging.logDouble("/Energy/BreakerHeat", heat, "", Logging.Destination.BOTH);
    Logging.logDouble(
        "/Energy/ThermalBudgetA",
        Double.isFinite(lastThermalBudgetAmps) ? lastThermalBudgetAmps : kMaxUnconstrainedTotalAmps,
        "A",
        Logging.Destination.LOG_ONLY);
    Logging.logDouble(
        "/Energy/DrivetrainBudgetA", lastDrivetrainBudgetAmps, "A", Logging.Destination.LOG_ONLY);
  }
}
