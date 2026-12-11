// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.overture.lib.energy.MechanismCurrentLimiter;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.overture.lib.sensors.OverCANCoder;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.utils.HardwareConfigQueue;
import com.overture.lib.utils.PhoenixUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotState;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Real-hardware Phoenix 6 implementation of {@link MechanismIO}.
 *
 * <p>Creates and configures the leader and follower {@link OverTalonFX} motors and optional {@link
 * OverCANCoder}, bundles every CAN status signal into one fast <em>batched read</em> per 20 ms
 * tick, reuses control request objects to avoid Java garbage-collection pauses, splits {@link
 * com.overture.lib.energy.EnergyBudget} supply current caps evenly via {@link
 * MechanismCurrentLimiter}, and runs slow CAN config writes (like Brake/Coast switching) on the
 * background {@link HardwareConfigQueue} thread so the main robot loop never stalls.
 */
final class PhoenixMechanismIO implements MechanismIO {
  private static final double kSlowSignalHz = 4.0;
  private static final double kMediumSignalHz = 50.0;
  private static final double kRioCurrentSignalHz = 25.0;
  private static final double kFollowerLeaderSignalHz = 100.0;
  private static final double kRioFollowerLeaderSignalHz = 50.0;
  private static final double kRemoteSensorSignalHz = 100.0;
  private static final double kRioRemoteSensorSignalHz = 50.0;
  private static final double kConfigApplyTimeoutSec = 0.05;

  private final OverTalonFX leader;
  private final OverTalonFX[] allMotors;
  private final OverCANCoder absoluteEncoder;
  private final double absoluteEncoderRatio;
  private boolean startupAbsoluteSeedPending;
  private final CurrentLimitsConfigs baseCurrentLimits;
  private final MotorOutputConfigs baseMotorOutput;

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current>[] supplySignals;
  private final StatusSignal<Current>[] statorSignals;
  private final StatusSignal<Temperature>[] tempSignals;
  private final StatusSignal<Angle> absEncoderSignal;
  private final BaseStatusSignal[] batchedSignals;

  private final VoltageOut voltageReq;
  private final PositionVoltage positionReq;
  private final MotionMagicVoltage motionMagicReq;
  private final DynamicMotionMagicVoltage dynamicMotionMagicReq;
  private final VelocityVoltage velocityReq;
  private final MotionMagicVelocityVoltage motionMagicVelocityReq;

  /**
   * Creates the Phoenix 6 TalonFX motors and optional CANcoder, applies all settings, links every
   * follower to the leader, seeds startup position if using {@code SEED_ON_STARTUP}, and configures
   * batched CAN status signals.
   *
   * @param config resolved read-only mechanism motor configuration
   */
  @SuppressWarnings("unchecked")
  PhoenixMechanismIO(MechanismMotorConfig config) {
    Objects.requireNonNull(config, "config");
    TalonFXConfiguration talonConfig = buildTalonFXConfiguration(config);
    this.baseMotorOutput = copyMotorOutput(talonConfig.MotorOutput);
    this.baseCurrentLimits =
        MechanismCurrentLimiter.buildUpdatedLimits(
            talonConfig.CurrentLimits, talonConfig.CurrentLimits.SupplyCurrentLimit);

    AbsoluteEncoderConfig absCfg = config.absoluteEncoder();
    this.absoluteEncoder =
        absCfg != null ? new OverCANCoder(absCfg.canCoder(), config.canBus()) : null;
    this.absoluteEncoderRatio = absCfg != null ? absCfg.sensorToMechanismRatio() : 1.0;

    this.allMotors = createMotors(config, talonConfig);
    this.leader = allMotors[0];

    boolean foc = config.enableFOC();
    this.voltageReq = new VoltageOut(0.0).withEnableFOC(foc);
    this.positionReq = new PositionVoltage(0.0).withEnableFOC(foc);
    this.motionMagicReq = new MotionMagicVoltage(0.0).withEnableFOC(foc);
    this.dynamicMotionMagicReq = new DynamicMotionMagicVoltage(0.0, 0.0, 0.0).withEnableFOC(foc);
    this.velocityReq = new VelocityVoltage(0.0).withEnableFOC(foc);
    this.motionMagicVelocityReq = new MotionMagicVelocityVoltage(0.0).withEnableFOC(foc);

    this.positionSignal = leader.getPosition(false);
    this.velocitySignal = leader.getVelocity(false);
    this.voltageSignal = leader.getMotorVoltage(false);
    this.supplySignals = new StatusSignal[allMotors.length];
    this.statorSignals = new StatusSignal[allMotors.length];
    this.tempSignals = new StatusSignal[allMotors.length];
    this.absEncoderSignal =
        absoluteEncoder != null ? absoluteEncoder.getAbsolutePosition(false) : null;
    this.batchedSignals = collectAndConfigureSignals(config);
    this.startupAbsoluteSeedPending =
        absCfg != null
            && absCfg.mode() == AbsoluteEncoderConfig.FeedbackMode.SEED_ON_STARTUP
            && absEncoderSignal != null;
    BaseStatusSignal.refreshAll(batchedSignals);
    seedStartupAbsoluteEncoderIfReady();
  }

  /**
   * Creates the leader TalonFX plus every mechanically linked follower motor, configuring each
   * follower to mirror (aligned or opposed) the leader's output.
   */
  private static OverTalonFX[] createMotors(
      MechanismMotorConfig config, TalonFXConfiguration talonConfig) {
    List<FollowerConfig> followerConfigs = config.followers();
    OverTalonFX[] motors = new OverTalonFX[1 + followerConfigs.size()];
    motors[0] = new OverTalonFX(talonConfig, config.leaderCanId(), config.canBus());
    for (int i = 0; i < followerConfigs.size(); i++) {
      FollowerConfig fc = followerConfigs.get(i);
      OverTalonFX follower = new OverTalonFX(talonConfig, fc.canId(), config.canBus());
      follower.setFollow(config.leaderCanId(), fc.opposed());
      motors[i + 1] = follower;
    }
    return motors;
  }

  /**
   * Sets CAN bus publish rates for every sensor signal (fast for position/velocity, medium 50 Hz
   * for voltage/currents, slow 4 Hz for temperature) and returns them in one array for a single
   * batched refresh each tick.
   */
  private BaseStatusSignal[] collectAndConfigureSignals(MechanismMotorConfig config) {
    boolean canFd = config.canBus().isNetworkFD();
    double currentHz = canFd ? kMediumSignalHz : kRioCurrentSignalHz;
    double posHz = canFd ? config.positionUpdateHz() : Math.min(config.positionUpdateHz(), 50.0);
    double velHz = canFd ? config.velocityUpdateHz() : Math.min(config.velocityUpdateHz(), 50.0);
    List<BaseStatusSignal> all = new ArrayList<>(4 + allMotors.length * 3);
    positionSignal.setUpdateFrequency(posHz);
    velocitySignal.setUpdateFrequency(velHz);
    voltageSignal.setUpdateFrequency(kMediumSignalHz);
    all.add(positionSignal);
    all.add(velocitySignal);
    all.add(voltageSignal);

    for (int i = 0; i < allMotors.length; i++) {
      supplySignals[i] = allMotors[i].getSupplyCurrent(false);
      statorSignals[i] = allMotors[i].getStatorCurrent(false);
      tempSignals[i] = allMotors[i].getDeviceTemp(false);
      supplySignals[i].setUpdateFrequency(currentHz);
      statorSignals[i].setUpdateFrequency(currentHz);
      tempSignals[i].setUpdateFrequency(kSlowSignalHz);
      all.add(supplySignals[i]);
      all.add(statorSignals[i]);
      all.add(tempSignals[i]);
    }
    if (absEncoderSignal != null) {
      absEncoderSignal.setUpdateFrequency(posHz);
      all.add(absEncoderSignal);
    }
    optimizeMechanismBus(config, canFd);
    return all.toArray(BaseStatusSignal[]::new);
  }

  /**
   * Preserves follower leader outputs and fused/remote CANcoder feedback signals before optimizing
   * all unused mechanism signals down to CTRE's default 4 Hz logging floor. Uses 50 Hz caps on
   * standard 1 Mbps RIO CAN 2.0 buses to avoid bus saturation and remote-sensor timeouts.
   */
  private void optimizeMechanismBus(MechanismMotorConfig config, boolean canFd) {
    if (allMotors.length > 1) {
      double leaderHz =
          canFd
              ? Math.max(config.positionUpdateHz(), kFollowerLeaderSignalHz)
              : kRioFollowerLeaderSignalHz;
      BaseStatusSignal.setUpdateFrequencyForAll(
          leaderHz, leader.getDutyCycle(false), voltageSignal, leader.getTorqueCurrent(false));
    }
    AbsoluteEncoderConfig absCfg = config.absoluteEncoder();
    if (absoluteEncoder != null && absCfg != null) {
      if (absCfg.mode() == AbsoluteEncoderConfig.FeedbackMode.FUSED_CANCODER
          || absCfg.mode() == AbsoluteEncoderConfig.FeedbackMode.REMOTE_CANCODER) {
        double remoteHz =
            canFd
                ? Math.max(config.positionUpdateHz(), kRemoteSensorSignalHz)
                : kRioRemoteSensorSignalHz;
        BaseStatusSignal.setUpdateFrequencyForAll(
            remoteHz, absoluteEncoder.getPosition(false), absoluteEncoder.getVelocity(false));
        absoluteEncoder.getMagnetHealth(false).setUpdateFrequency(kSlowSignalHz);
      }
      PhoenixUtil.tryUntilOK(
          PhoenixUtil.kDefaultBootAttempts, absoluteEncoder::optimizeBusUtilization);
    }
    PhoenixUtil.tryUntilOK(
        PhoenixUtil.kDefaultBootAttempts,
        () -> ParentDevice.optimizeBusUtilizationForAll(allMotors));
  }

  /**
   * Copies the single absolute CANcoder's angle into the leader's internal rotor sensor once the
   * CANcoder is connected and reports a valid reading (retrying automatically on early ticks if the
   * CANcoder had not published yet during constructor execution).
   */
  private void seedStartupAbsoluteEncoderIfReady() {
    if (!startupAbsoluteSeedPending || absoluteEncoder == null || absEncoderSignal == null) {
      return;
    }
    if (!absoluteEncoder.isConnected() || !absEncoderSignal.getStatus().isOK()) {
      return;
    }
    double absRot = absEncoderSignal.getValueAsDouble();
    if (Double.isFinite(absRot)) {
      leader.setPosition(absRot / absoluteEncoderRatio);
      startupAbsoluteSeedPending = false;
    }
  }

  @Override
  public void updateInputs(Inputs inputs) {
    BaseStatusSignal.refreshAll(batchedSignals);
    if (startupAbsoluteSeedPending) {
      seedStartupAbsoluteEncoderIfReady();
      positionSignal.refresh();
    }
    inputs.positionMechanismUnits = positionSignal.getValueAsDouble();
    inputs.velocityMechanismUnitsPerSec = velocitySignal.getValueAsDouble();
    inputs.appliedVolts = voltageSignal.getValueAsDouble();
    aggregateMotorSignals(inputs);
    if (absoluteEncoder != null && absEncoderSignal != null) {
      absoluteEncoder.updateConnectionAlert();
      inputs.absoluteEncoderConnected = absoluteEncoder.isConnected();
      inputs.absoluteEncoderPositionUnits =
          absEncoderSignal.getValueAsDouble() / absoluteEncoderRatio;
    } else {
      inputs.absoluteEncoderConnected = true;
      inputs.absoluteEncoderPositionUnits = Double.NaN;
    }
  }

  /**
   * Aggregates supply/stator currents, max temperature, and connection alerts across all motors.
   */
  private void aggregateMotorSignals(Inputs inputs) {
    double sumSupply = 0.0;
    double maxStator = 0.0;
    double maxTemp = 0.0;
    boolean followersOk = true;
    for (int i = 0; i < allMotors.length; i++) {
      allMotors[i].updateConnectionAlert();
      if (i == 0) {
        inputs.leaderConnected = allMotors[0].isConnected();
      } else {
        followersOk &= allMotors[i].isConnected();
      }
      double supply = supplySignals[i].getValueAsDouble();
      if (Double.isFinite(supply) && supply > 0.0) {
        sumSupply += supply;
      }
      double stator = Math.abs(statorSignals[i].getValueAsDouble());
      if (Double.isFinite(stator) && stator > maxStator) {
        maxStator = stator;
      }
      double temp = tempSignals[i].getValueAsDouble();
      if (Double.isFinite(temp) && temp > maxTemp) {
        maxTemp = temp;
      }
    }
    inputs.allFollowersConnected = followersOk;
    inputs.totalSupplyCurrentAmps = sumSupply;
    inputs.maxStatorCurrentAmps = maxStator;
    inputs.maxTempCelsius = maxTemp;
  }

  @Override
  public void setVoltage(double volts) {
    leader.setControl(voltageReq.withOutput(volts).withIgnoreSoftwareLimits(false));
  }

  @Override
  public void setVoltageIgnoringSoftLimits(double volts) {
    leader.setControl(voltageReq.withOutput(volts).withIgnoreSoftwareLimits(true));
  }

  @Override
  public void setPosition(
      double mechanismUnits, double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    leader.setControl(
        positionReq
            .withPosition(mechanismUnits)
            .withVelocity(velocityUnitsPerSec)
            .withFeedForward(arbitraryFeedForwardVolts));
  }

  @Override
  public void setMotionMagicPosition(double mechanismUnits, double arbitraryFeedForwardVolts) {
    leader.setControl(
        motionMagicReq.withPosition(mechanismUnits).withFeedForward(arbitraryFeedForwardVolts));
  }

  @Override
  public void setDynamicMotionMagicPosition(
      double mechanismUnits,
      double cruiseVelocityUnitsPerSec,
      double accelerationUnitsPerSec2,
      double jerkUnitsPerSec3,
      double arbitraryFeedForwardVolts) {
    leader.setControl(
        dynamicMotionMagicReq
            .withPosition(mechanismUnits)
            .withVelocity(cruiseVelocityUnitsPerSec)
            .withAcceleration(accelerationUnitsPerSec2)
            .withJerk(jerkUnitsPerSec3)
            .withFeedForward(arbitraryFeedForwardVolts));
  }

  @Override
  public void setVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    leader.setControl(
        velocityReq.withVelocity(velocityUnitsPerSec).withFeedForward(arbitraryFeedForwardVolts));
  }

  @Override
  public void setMotionMagicVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    leader.setControl(
        motionMagicVelocityReq
            .withVelocity(velocityUnitsPerSec)
            .withFeedForward(arbitraryFeedForwardVolts));
  }

  @Override
  public void setSensorPosition(double mechanismUnits) {
    leader.setPosition(mechanismUnits);
  }

  @Override
  public void setSupplyCurrentLimitPerMotorAmps(double perMotorAmps) {
    if (!Double.isFinite(perMotorAmps) || perMotorAmps <= 0.0) {
      return;
    }
    CurrentLimitsConfigs next =
        MechanismCurrentLimiter.buildUpdatedLimits(baseCurrentLimits, perMotorAmps);
    HardwareConfigQueue.enqueueWhenSimEnabled(
        () -> {
          for (OverTalonFX motor : allMotors) {
            if (RobotBase.isSimulation() && !RobotState.isEnabled()) {
              return;
            }
            PhoenixUtil.applyRuntimeConfig(
                () -> motor.getConfigurator().apply(next, kConfigApplyTimeoutSec),
                "Mechanism motor " + motor.getDeviceID());
          }
        });
  }

  /**
   * Translates an immutable vendor-free {@link MechanismMotorConfig} into a Phoenix 6 {@link
   * TalonFXConfiguration} and applies any optional customizer escape hatch.
   *
   * @param config resolved mechanism motor configuration
   * @return ready-to-apply Phoenix 6 configuration
   */
  static TalonFXConfiguration buildTalonFXConfiguration(MechanismMotorConfig config) {
    Objects.requireNonNull(config, "config");
    TalonFXConfiguration cfg =
        new TalonFXConfiguration()
            .withMotorOutput(buildMotorOutput(config))
            .withFeedback(buildFeedback(config))
            .withCurrentLimits(buildCurrentLimits(config))
            .withSlot0(buildSlot0(config))
            .withMotionMagic(buildMotionMagic(config))
            .withSoftwareLimitSwitch(buildSoftLimits(config));
    if (config.talonCustomizer() != null) {
      config.talonCustomizer().accept(cfg);
    }
    return cfg;
  }

  /** Translates inversion and library {@link NeutralMode} to CTRE {@link MotorOutputConfigs}. */
  private static MotorOutputConfigs buildMotorOutput(MechanismMotorConfig config) {
    NeutralModeValue mode =
        config.neutralMode() == NeutralMode.COAST ? NeutralModeValue.Coast : NeutralModeValue.Brake;
    InvertedValue inv =
        config.inverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    return new MotorOutputConfigs().withNeutralMode(mode).withInverted(inv);
  }

  /** Translates gear ratios and optional fused/remote CANcoder to CTRE {@link FeedbackConfigs}. */
  private static FeedbackConfigs buildFeedback(MechanismMotorConfig config) {
    FeedbackConfigs fb =
        new FeedbackConfigs().withSensorToMechanismRatio(config.sensorToMechanismRatio());
    AbsoluteEncoderConfig abs = config.absoluteEncoder();
    if (abs != null) {
      if (abs.mode() == AbsoluteEncoderConfig.FeedbackMode.FUSED_CANCODER) {
        fb.withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
            .withFeedbackRemoteSensorID(abs.canCoder().CanCoderId)
            .withRotorToSensorRatio(abs.rotorToSensorRatio())
            .withSensorToMechanismRatio(abs.sensorToMechanismRatio());
      } else if (abs.mode() == AbsoluteEncoderConfig.FeedbackMode.REMOTE_CANCODER) {
        fb.withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder)
            .withFeedbackRemoteSensorID(abs.canCoder().CanCoderId)
            .withSensorToMechanismRatio(abs.sensorToMechanismRatio());
      }
    }
    return fb;
  }

  /** Translates stator and supply limits to CTRE {@link CurrentLimitsConfigs}. */
  private static CurrentLimitsConfigs buildCurrentLimits(MechanismMotorConfig config) {
    CurrentLimitsConfigs limits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(config.statorCurrentLimitAmps() > 0.0)
            .withStatorCurrentLimit(config.statorCurrentLimitAmps())
            .withSupplyCurrentLimitEnable(config.supplyCurrentLimitAmps() > 0.0)
            .withSupplyCurrentLimit(config.supplyCurrentLimitAmps());
    if (config.supplyCurrentLowerLimitAmps() > 0.0 && config.supplyCurrentLowerTimeSec() > 0.0) {
      limits
          .withSupplyCurrentLowerLimit(config.supplyCurrentLowerLimitAmps())
          .withSupplyCurrentLowerTime(config.supplyCurrentLowerTimeSec());
    }
    return limits;
  }

  /** Translates Slot 0 PID/FF gains and gravity profile to CTRE {@link Slot0Configs}. */
  private static Slot0Configs buildSlot0(MechanismMotorConfig config) {
    Slot0Configs slot =
        new Slot0Configs()
            .withKP(config.kP())
            .withKI(config.kI())
            .withKD(config.kD())
            .withKS(config.kS())
            .withKV(config.kV())
            .withKG(config.kG())
            .withKA(config.kA());
    switch (config.gravityCompensation()) {
      case ELEVATOR_STATIC -> slot.withGravityType(GravityTypeValue.Elevator_Static);
      case ARM_COSINE -> slot.withGravityType(GravityTypeValue.Arm_Cosine);
      case NONE -> {}
    }
    return slot;
  }

  /** Translates cruise, acceleration, and jerk settings to CTRE {@link MotionMagicConfigs}. */
  private static MotionMagicConfigs buildMotionMagic(MechanismMotorConfig config) {
    return new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(config.motionMagicCruiseVelocity())
        .withMotionMagicAcceleration(config.motionMagicAcceleration())
        .withMotionMagicJerk(config.motionMagicJerk());
  }

  /** Translates software limits to CTRE {@link SoftwareLimitSwitchConfigs}. */
  private static SoftwareLimitSwitchConfigs buildSoftLimits(MechanismMotorConfig config) {
    return new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitEnable(config.forwardSoftLimitEnabled())
        .withForwardSoftLimitThreshold(config.forwardSoftLimitUnits())
        .withReverseSoftLimitEnable(config.reverseSoftLimitEnabled())
        .withReverseSoftLimitThreshold(config.reverseSoftLimitUnits());
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    if (baseMotorOutput.NeutralMode == NeutralModeValue.Coast) {
      return;
    }
    MotorOutputConfigs next =
        copyMotorOutput(baseMotorOutput)
            .withNeutralMode(coast ? NeutralModeValue.Coast : baseMotorOutput.NeutralMode);
    HardwareConfigQueue.enqueueNeutralMode(
        coast,
        () -> {
          for (OverTalonFX motor : allMotors) {
            if (!coast && RobotBase.isSimulation() && !RobotState.isEnabled()) {
              return;
            }
            PhoenixUtil.applyRuntimeConfig(
                () -> motor.getConfigurator().apply(next, kConfigApplyTimeoutSec),
                "Mechanism motor " + motor.getDeviceID());
          }
        });
  }

  @Override
  public int getMotorCount() {
    return allMotors.length;
  }

  @Override
  public void close() {
    for (OverTalonFX motor : allMotors) {
      motor.close();
    }
    if (absoluteEncoder != null) {
      absoluteEncoder.close();
    }
  }

  /** Defensively copies {@link MotorOutputConfigs} to avoid cross-thread mutation. */
  private static MotorOutputConfigs copyMotorOutput(MotorOutputConfigs src) {
    return new MotorOutputConfigs()
        .withInverted(src.Inverted)
        .withNeutralMode(src.NeutralMode)
        .withDutyCycleNeutralDeadband(src.DutyCycleNeutralDeadband)
        .withPeakForwardDutyCycle(src.PeakForwardDutyCycle)
        .withPeakReverseDutyCycle(src.PeakReverseDutyCycle)
        .withControlTimesyncFreqHz(src.ControlTimesyncFreqHz);
  }
}
