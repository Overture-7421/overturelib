// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ElevatorMechanismTest {
  private MockLogSink logSink;

  @BeforeEach
  void setUp() {
    HAL.initialize(500, 0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    Logging.resetSink();
  }

  @Test
  void resolvesLinearTalonConfigClampsTargetsAndTracksExtension() {
    ElevatorMechanism.Config cfg =
        ElevatorMechanism.Config.builder("Elevator", 20, new CANBus("rio"))
            .addFollower(21, false)
            .gearRatio(10.0)
            .drumRadiusMeters(0.025)
            .rangeMeters(0.0, 1.45)
            .startingHeightMeters(0.0)
            .toleranceMeters(0.03)
            .pid(32.0, 0.0, 0.4)
            .feedforward(0.12, 1.25, 0.25)
            .motionMagic(2.6, 6.5)
            .currentLimitsAmps(80.0, 50.0)
            .build();

    assertEquals(
        MechanismMotorConfig.GravityCompensation.ELEVATOR_STATIC,
        cfg.motorConfig().gravityCompensation());
    assertEquals(10.0 / (2.0 * Math.PI * 0.025), cfg.motorConfig().sensorToMechanismRatio(), 1e-6);
    assertTrue(cfg.motorConfig().forwardSoftLimitEnabled());
    assertEquals(1.45, cfg.motorConfig().forwardSoftLimitUnits(), 1e-6);

    TalonFXConfiguration talonCfg = PhoenixMechanismIO.buildTalonFXConfiguration(cfg.motorConfig());
    assertEquals(GravityTypeValue.Elevator_Static, talonCfg.Slot0.GravityType);
    assertEquals(10.0 / (2.0 * Math.PI * 0.025), talonCfg.Feedback.SensorToMechanismRatio, 1e-6);
    assertTrue(talonCfg.SoftwareLimitSwitch.ForwardSoftLimitEnable);
    assertEquals(1.45, talonCfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold, 1e-6);

    InMemoryMechanismIO io = new InMemoryMechanismIO(2);
    try (ElevatorMechanism elevator = new ElevatorMechanism(cfg, io, () -> 1.0, () -> true)) {
      assertEquals(1, io.updateInputsCalls);
      elevator.setTargetMeters(2.0);
      assertEquals(1.45, elevator.getTargetMeters(), 1e-6);
      assertEquals(InMemoryMechanismIO.Mode.MOTION_MAGIC_POSITION, io.lastMode);
      assertEquals(1.45, io.lastCommandValue, 1e-6);

      io.positionUnits = 0.725;
      elevator.periodic();
      assertEquals(0.5, elevator.getExtensionFraction(), 1e-6);
      assertFalse(elevator.isAtTarget());

      elevator.setTargetMetersSlow(0.5, 0.5, 0.4);
      assertEquals(InMemoryMechanismIO.Mode.DYNAMIC_MOTION_MAGIC_POSITION, io.lastMode);
      assertEquals(1.3, io.lastDynamicCruise, 1e-6);
      assertEquals(2.6, io.lastDynamicAccel, 1e-6);

      elevator.addOffsetMeters(0.05);
      elevator.setTargetMeters(0.5);
      assertEquals(0.55, elevator.getTargetMeters(), 1e-6);
      assertEquals(0.725, logSink.doubles.get("/Elevator/HeightM"), 1e-6);
    }
  }

  @Test
  void hardStopHomingBypassesSoftLimitsAndGatesClosedLoopWhenRequired() {
    HomingConfig homingCfg =
        HomingConfig.velocitySettled(-1.5, 0.02, 0.10, 0.0)
            .withMinStatorCurrentAmps(15.0)
            .withRequireHomingBeforeClosedLoop(true);
    ElevatorMechanism.Config cfg =
        ElevatorMechanism.Config.builder("Elevator", 20, new CANBus("rio"))
            .rotorRotationsPerMeter(60.0)
            .rangeMeters(0.0, 1.45)
            .homing(homingCfg)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    AtomicReference<Double> clock = new AtomicReference<>(0.0);
    try (ElevatorMechanism elevator = new ElevatorMechanism(cfg, io, clock::get, () -> true)) {
      assertFalse(elevator.isHomed());
      elevator.setTargetMeters(0.8);
      assertEquals(InMemoryMechanismIO.Mode.NONE, io.lastMode);

      Command home = elevator.homeCommand();
      CommandScheduler.getInstance().schedule(home);
      io.positionUnits = 0.25;
      io.velocityUnitsPerSec = -0.10;
      io.maxStatorCurrentAmps = 5.0;

      clock.set(0.02);
      CommandScheduler.getInstance().run();
      assertEquals(InMemoryMechanismIO.Mode.VOLTAGE_IGNORE_SOFT_LIMITS, io.lastMode);
      assertEquals(-1.5, io.lastCommandValue, 1e-6);

      // Interrupting before hard-stop contact settles stops output with soft limits re-enabled and
      // leaves elevator unhomed.
      home.cancel();
      clock.set(0.04);
      CommandScheduler.getInstance().run();
      assertFalse(elevator.isHomed());
      assertEquals(InMemoryMechanismIO.Mode.VOLTAGE, io.lastMode);
      assertEquals(0.0, io.lastCommandValue, 1e-6);

      // NaN target/scales never corrupt setpoint or Dynamic Motion Magic profile.
      elevator.setTargetMeters(Double.NaN);
      elevator.setTargetMetersSlow(Double.NaN, Double.NaN, Double.NaN);
      assertTrue(Double.isFinite(elevator.getTargetMeters()));

      Command homeAgain = elevator.homeCommand();
      CommandScheduler.getInstance().schedule(homeAgain);
      clock.set(0.06);
      CommandScheduler.getInstance().run();
      assertEquals(-1.5, io.lastCommandValue, 1e-6);

      // Hit hard stop: low speed and elevated stator current for >= 0.10 s.
      io.velocityUnitsPerSec = 0.005;
      io.maxStatorCurrentAmps = 22.0;
      for (int i = 1; i <= 7; i++) {
        clock.set(0.06 + i * 0.02);
        CommandScheduler.getInstance().run();
      }
      assertTrue(elevator.isHomed());
      assertEquals(0.0, elevator.getHeightMeters(), 1e-6);
      assertEquals(0.0, io.lastCommandValue, 1e-6);

      elevator.setTargetMeters(0.8);
      assertEquals(InMemoryMechanismIO.Mode.MOTION_MAGIC_POSITION, io.lastMode);
      assertEquals(0.8, io.lastCommandValue, 1e-6);
    }
  }

  @Test
  void integratesEnergyBudgetCoastPolicyAndOverTempAlert() {
    try (EnergyBudget budget = new EnergyBudget(120.0, null)) {
      ElevatorMechanism.Config cfg =
          ElevatorMechanism.Config.builder("Elevator", 20, new CANBus("rio"))
              .addFollower(21, false)
              .rotorRotationsPerMeter(60.0)
              .rangeMeters(0.0, 1.45)
              .currentLimitsAmps(80.0, 50.0)
              .energyBudget(budget, EnergyBudget.kPriorityAuxiliary, 20.0)
              .coastRequest(CoastRequest.AUTOMATIC)
              .tempWarningCelsius(65.0)
              .build();

      InMemoryMechanismIO io = new InMemoryMechanismIO(2);
      AtomicReference<Double> clock = new AtomicReference<>(0.0);
      AtomicBoolean enabled = new AtomicBoolean(true);
      try (ElevatorMechanism elevator = new ElevatorMechanism(cfg, io, clock::get, enabled::get)) {
        io.totalSupplyCurrentAmps = 42.0;
        io.maxTempCelsius = 72.0;
        clock.set(0.02);
        elevator.periodic();
        assertTrue(elevator.isOverheated());

        // EnergyBudget observes reported elevator draw (42 A + 4 A electronics + 10 A drive).
        budget.update(200.0, 10.0, 40.0, 200.0, 0.02, 1.0);
        assertEquals(56.0, budget.getLastTotalCurrentAmps(), 1e-6);

        // Severe sag throttles 2-motor elevator from 100 A total (50 A/motor) to 40 A total (20
        // A/motor floor) across MechanismIO.
        budget.update(40.0, 10.0, 40.0, 200.0, 0.02, 5.0);
        assertEquals(20.0, io.lastSupplyLimitPerMotorAmps, 1e-6);
        assertEquals(1, io.appliedSupplyLimitsPerMotor.size());

        // Small adjustment inside 2.5 A/motor deadband is suppressed before crossing MechanismIO.
        elevator.setSupplyCurrentLimitAmps(43.0);
        assertEquals(1, io.appliedSupplyLimitsPerMotor.size());

        // Disable at rest for > 0.5 s -> automatic coast engages; re-enabling restores brake.
        enabled.set(false);
        io.velocityUnitsPerSec = 0.0;
        for (int i = 1; i <= 30; i++) {
          clock.set(0.02 + i * 0.02);
          elevator.periodic();
        }
        assertTrue(elevator.isCoasting());
        assertTrue(io.lastNeutralCoast);

        enabled.set(true);
        clock.set(1.0);
        elevator.periodic();
        assertFalse(elevator.isCoasting());
        assertFalse(io.lastNeutralCoast);
      }

      // After elevator closes, EnergyBudget drops its stale reported draw and callback cleanly.
      budget.update(200.0, 10.0, 40.0, 200.0, 0.02, 10.0);
      assertEquals(14.0, budget.getLastTotalCurrentAmps(), 1e-6);
    }
  }
}
