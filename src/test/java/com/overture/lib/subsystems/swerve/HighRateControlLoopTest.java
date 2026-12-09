// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.overture.lib.subsystems.swerve.dynamics.DrivetrainDynamics.ModuleCommand;
import com.overture.lib.tunables.MockTunableBackend;
import com.overture.lib.tunables.Tunables;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.MockLogSink;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class HighRateControlLoopTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class QueuedSimIO implements DrivetrainIO {
    final List<OdometrySample> queued = new ArrayList<>();
    int commandBatchCount = 0;
    Rotation2d yaw = Rotation2d.kZero;
    SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };

    @Override
    public void readInputs(Inputs out) {
      out.odometrySamples.clear();
      out.odometrySamples.addAll(queued);
      queued.clear();
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i] =
            new SwerveModulePosition(positions[i].distanceMeters, positions[i].angle);
        out.moduleStates[i] = new SwerveModuleState();
        out.driveStatorCurrentsA[i] = 0.0;
        out.driveSupplyCurrentsA[i] = 0.0;
        out.driveVoltagesV[i] = 0.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = 0.0;
      out.linearAccelRobot = new Translation2d();
      out.batteryVoltageV = 12.2;
    }

    @Override
    public int drainHighRateSamples(List<OdometrySample> out) {
      int n = queued.size();
      out.addAll(queued);
      queued.clear();
      return n;
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      commandBatchCount++;
    }

    @Override
    public void setVoltageDriveStraight(double volts) {}

    @Override
    public void updateConnectionAlerts() {}
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    Tunables.reset();
    tunableBackend = new MockTunableBackend();
    Tunables.registerBackend("", tunableBackend);
    logSink = new MockLogSink();
    Logging.registerSink(logSink);
  }

  @AfterEach
  void tearDown() {
    Tunables.reset();
    Logging.resetSink();
  }

  @Test
  void midTickDrainsOdometryRunsFollowHighRateAndHonorsCadenceAndWatchdog() {
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
            .controlLoopHz(100.0)
            .moduleGeometryMeters(Units.inchesToMeters(22.25), Units.inchesToMeters(21.75))
            .drivetrain(
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                7.03,
                287.0 / 11.0,
                Units.inchesToMeters(4.0))
            .massKg(60.0)
            .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
            .currentLimitsAmps(120.0, 60.0)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                new ModuleWiring("Back Right", 6, 5, 10, 0.0))
            .build();
    QueuedSimIO io = new QueuedSimIO();
    double[] now = {1.000};
    boolean[] enabled = {true};
    AtomicInteger controllerCalls = new AtomicInteger();
    double[] lastSeenPoseX = {0.0};

    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> enabled[0])) {
      Command follow =
          chassis.followHighRate(
              state -> {
                controllerCalls.incrementAndGet();
                lastSeenPoseX[0] = state.pose().getX();
                return HighRateChassisController.ControlOutput.of(new ChassisSpeeds(1.5, 0.0, 0.0));
              });
      follow.initialize();

      // Main 50 Hz tick at t = 1.020 s -> 1 control step.
      now[0] = 1.020;
      chassis.periodic();
      chassis.flushOutputs();
      assertEquals(1, io.commandBatchCount);
      assertEquals(1, controllerCalls.get());

      // Calling mid-tick only 2 ms later must be skipped by cadence guard.
      now[0] = 1.022;
      chassis.stepHighRateTick();
      assertEquals(1, io.commandBatchCount);

      // Queue a fresh mid-tick odometry sample advancing +0.05 m in +X at t = 1.030 s.
      SwerveModulePosition[] moved = {
        new SwerveModulePosition(0.05, Rotation2d.kZero),
        new SwerveModulePosition(0.05, Rotation2d.kZero),
        new SwerveModulePosition(0.05, Rotation2d.kZero),
        new SwerveModulePosition(0.05, Rotation2d.kZero)
      };
      io.queued.add(
          new OdometrySample(1.030, Rotation2d.kZero, moved, Double.NaN, Double.NaN, 0.0, 0.0));
      now[0] = 1.030;
      chassis.stepHighRateTick();
      assertEquals(2, io.commandBatchCount);
      assertEquals(2, controllerCalls.get());
      assertEquals(0.05, lastSeenPoseX[0], 1e-3);

      // Next 50 Hz tick reports 2 total control steps for the 20 ms cycle.
      now[0] = 1.040;
      io.positions = moved;
      chassis.periodic();
      chassis.flushOutputs();
      assertEquals(2.0, logSink.doubles.get("/Swerve/LoopTime/ControlStepsPerLoop"), 1e-9);

      // Watchdog expires after 60 ms without a 50 Hz refresh -> mid-tick stops dispatching.
      int beforeTimeout = io.commandBatchCount;
      now[0] = 1.150;
      chassis.stepHighRateTick();
      assertEquals(beforeTimeout, io.commandBatchCount);

      // Disabled robot never executes mid-ticks.
      enabled[0] = false;
      now[0] = 1.160;
      chassis.periodic();
      chassis.flushOutputs();
      int afterDisable = io.commandBatchCount;
      now[0] = 1.170;
      chassis.stepHighRateTick();
      assertEquals(afterDisable, io.commandBatchCount);

      follow.end(false);
    }
  }

  @Test
  void intentWatchdogAndIntervalGuardsValidateCorrectly() {
    try (HighRateControlLoop loop = new HighRateControlLoop(100.0, () -> {})) {
      assertEquals(100.0, loop.getRateHz(), 1e-9);
      assertFalse(loop.shouldRunMidTick(1.004, 1.000));
      assertTrue(loop.shouldRunMidTick(1.010, 1.000));
      assertTrue(loop.activeIntentAt(1.0) == null);
    }
  }
}
