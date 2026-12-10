// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.overture.lib.math.InterpolatingTable;
import com.overture.lib.math.ShotSolution;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ArmMechanismTest {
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
  void configuresArmCosineFusedCanCoderAndTracksReversedDeployFraction() {
    CanCoderConfig cc = new CanCoderConfig();
    cc.CanCoderId = 31;
    cc.Offset = 0.12;

    ArmMechanism.Config cfg =
        ArmMechanism.Config.builder("IntakePivot", 20, new CANBus("rio"))
            .gearRatio(40.0)
            .rangeDegrees(4.0, 80.0)
            .toleranceDegrees(3.0)
            .pid(180.0, 0.0, 0.0)
            .feedforward(0.0, 4.8, 0.25)
            .motionMagic(2.0, 8.0)
            .absoluteEncoder(AbsoluteEncoderConfig.fused(cc, 40.0, 1.0))
            .customizeTalonConfig(t -> t.ClosedLoopRamps.withVoltageClosedLoopRampPeriod(0.04))
            .build();

    assertEquals(
        MechanismMotorConfig.GravityCompensation.ARM_COSINE,
        cfg.motorConfig().gravityCompensation());
    TalonFXConfiguration talonCfg = PhoenixMechanismIO.buildTalonFXConfiguration(cfg.motorConfig());
    assertEquals(GravityTypeValue.Arm_Cosine, talonCfg.Slot0.GravityType);
    assertEquals(FeedbackSensorSourceValue.FusedCANcoder, talonCfg.Feedback.FeedbackSensorSource);
    assertEquals(31, talonCfg.Feedback.FeedbackRemoteSensorID);
    assertEquals(40.0, talonCfg.Feedback.RotorToSensorRatio, 1e-6);
    assertEquals(1.0, talonCfg.Feedback.SensorToMechanismRatio, 1e-6);
    assertEquals(0.04, talonCfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod, 1e-6);

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    io.positionUnits = 80.0 / 360.0;
    try (ArmMechanism pivot = new ArmMechanism(cfg, io, () -> 1.0, () -> true)) {
      assertEquals(1, io.updateInputsCalls);
      assertEquals(0.0, pivot.getFractionBetween(80.0, 4.0), 1e-6);
      io.positionUnits = 42.0 / 360.0;
      pivot.periodic();
      assertEquals(0.5, pivot.getFractionBetween(80.0, 4.0), 1e-6);

      pivot.setTargetDegreesSlow(4.0, 0.25, 0.5);
      assertEquals(InMemoryMechanismIO.Mode.DYNAMIC_MOTION_MAGIC_POSITION, io.lastMode);
      assertEquals(4.0 / 360.0, io.lastCommandValue, 1e-6);
      assertEquals(0.5, io.lastDynamicCruise, 1e-6);
      assertEquals(4.0, io.lastDynamicAccel, 1e-6);
    }
  }

  @Test
  void hoodModeTracksShotSolutionWithoutGravityCompensation() {
    InterpolatingTable hoodTable = new InterpolatingTable(2.0, 5.0, 4.0, 20.0, 6.0, 35.0);
    ArmMechanism.Config cfg =
        ArmMechanism.Config.builder("Hood", 24, new CANBus("rio"))
            .gearRatio(94.9)
            .rangeDegrees(0.0, 36.0)
            .startingAngleDegrees(0.0)
            .gravityCompensation(false)
            .toleranceDegrees(2.0)
            .pid(474.5, 0.0, 0.0)
            .feedforward(0.0, 9.3)
            .motionMagic(2.5, 18.0)
            .build();

    InMemoryMechanismIO io = new InMemoryMechanismIO(1);
    ShotSolution validSol =
        new ShotSolution(
            Translation2d.kZero,
            Translation2d.kZero,
            Translation2d.kZero,
            Rotation2d.kZero,
            0.0,
            0.0,
            0.0,
            4.0,
            4.0,
            1.1,
            true);

    try (ArmMechanism hood = new ArmMechanism(cfg, io, () -> 1.0, () -> true)) {
      Command track = hood.trackShotSolution(() -> validSol, hoodTable);
      CommandScheduler.getInstance().schedule(track);
      CommandScheduler.getInstance().run();

      assertEquals(20.0, hood.getTargetDegrees(), 1e-6);
      assertEquals(20.0 / 360.0, io.lastCommandValue, 1e-6);
      assertFalse(hood.isAtAngleFor(validSol, hoodTable));

      io.positionUnits = 19.5 / 360.0;
      hood.periodic();
      assertTrue(hood.isAtAngleFor(validSol, hoodTable));
      assertEquals(19.5, logSink.doubles.get("/Hood/AngleDeg"), 1e-6);
    }
  }
}
