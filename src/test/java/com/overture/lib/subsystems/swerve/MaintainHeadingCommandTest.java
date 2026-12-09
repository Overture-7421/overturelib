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
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class MaintainHeadingCommandTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class SimpleIO implements DrivetrainIO {
    Rotation2d yaw = Rotation2d.kZero;
    double gyroOmega = 0.0;
    ModuleCommand[] lastCommands;

    @Override
    public void readInputs(Inputs out) {
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i] = new SwerveModulePosition();
        out.moduleStates[i] = new SwerveModuleState();
        out.driveStatorCurrentsA[i] = 0.0;
        out.driveSupplyCurrentsA[i] = 0.0;
        out.driveVoltagesV[i] = 0.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec = gyroOmega;
      out.linearAccelRobot = new Translation2d();
      out.batteryVoltageV = 12.2;
      out.odometrySamples.clear();
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      lastCommands = commands;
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
  void latchRequiresCalmSettleWindowAndResistsExternalPushes() {
    HeadingHoldMath.Config cfg = HeadingHoldMath.Config.defaults();
    HeadingHoldMath.State state = HeadingHoldMath.State.unlatched(Rotation2d.fromDegrees(30.0));

    // Spinning fast: must not accumulate settle time.
    state = HeadingHoldMath.step(state, true, 0.0, 0.5, Rotation2d.fromDegrees(35.0), 0.20, cfg);
    assertFalse(state.holding());
    assertEquals(0.0, state.settleSeconds(), 1e-9);

    // Calm for 0.20 s (< 0.25 s): still unlatched.
    state = HeadingHoldMath.step(state, true, 0.0, 0.05, Rotation2d.fromDegrees(40.0), 0.20, cfg);
    assertFalse(state.holding());
    assertEquals(0.20, state.settleSeconds(), 1e-9);

    // Calm another 0.06 s -> latches 42 deg.
    state = HeadingHoldMath.step(state, true, 0.0, 0.02, Rotation2d.fromDegrees(42.0), 0.06, cfg);
    assertTrue(state.holding());
    assertEquals(42.0, state.latchedHeading().getDegrees(), 1e-9);

    // Defender knocks robot 20 deg off at high omega while stick stays centered: latch MUST hold.
    state = HeadingHoldMath.step(state, true, 0.0, 2.5, Rotation2d.fromDegrees(62.0), 0.02, cfg);
    assertTrue(state.holding());
    assertEquals(42.0, state.latchedHeading().getDegrees(), 1e-9);

    // Driver moves stick -> immediately unlatches.
    state = HeadingHoldMath.step(state, true, 0.25, 0.0, Rotation2d.fromDegrees(60.0), 0.02, cfg);
    assertFalse(state.holding());
  }

  @Test
  void commandCorrectsHeadingDisturbanceAndYieldsToAimOverride() {
    SwerveChassisConfig cfg =
        SwerveChassisConfig.builder()
            .canBus("rio")
            .pigeonId(13)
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

    SimpleIO io = new SimpleIO();
    double[] now = {1.0};
    double[] stick = {0.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      MaintainHeadingCommand cmd =
          new MaintainHeadingCommand(
              chassis, () -> stick[0], HeadingHoldMath.Config.defaults(), () -> true);
      assertTrue(cmd.getRequirements().isEmpty());
      cmd.initialize();

      // Settle for 0.30 s at 0 deg -> latches 0 deg.
      for (int i = 0; i < 16; i++) {
        now[0] += 0.02;
        chassis.periodic();
        chassis.setTargetSpeeds(new ChassisSpeeds());
        cmd.execute();
        chassis.flushOutputs();
      }
      assertTrue(cmd.isHolding());
      assertEquals(0.0, cmd.getLatchedHeading().getDegrees(), 1e-6);

      // Defender bumps robot to +25 deg -> command generates negative restoring omega.
      io.yaw = Rotation2d.fromDegrees(25.0);
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds());
      cmd.execute();
      chassis.flushOutputs();
      assertTrue(cmd.isHolding());
      edu.wpi.first.math.kinematics.SwerveDriveKinematics kin =
          new edu.wpi.first.math.kinematics.SwerveDriveKinematics(cfg.profile.moduleLocations());
      SwerveModuleState[] targetStates = new SwerveModuleState[4];
      for (int i = 0; i < 4; i++) {
        targetStates[i] = io.lastCommands[i].targetState();
      }
      assertTrue(
          kin.toChassisSpeeds(targetStates).omegaRadiansPerSecond < -0.2,
          "expected restoring negative omega when bumped to +25 deg");
      assertTrue(logSink.booleans.get("/Swerve/MaintainHeading/Holding"));

      // Another modifier commands omega = +2.0 rad/s -> maintainHeading yields & unlatches.
      now[0] += 0.02;
      chassis.periodic();
      chassis.setTargetSpeeds(new ChassisSpeeds(0.0, 0.0, 2.0));
      cmd.execute();
      chassis.flushOutputs();
      assertFalse(cmd.isHolding());
    }
  }
}
