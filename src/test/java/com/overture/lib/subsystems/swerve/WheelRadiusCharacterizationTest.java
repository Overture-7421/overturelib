// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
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
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class WheelRadiusCharacterizationTest {
  private MockLogSink logSink;
  private MockTunableBackend tunableBackend;

  private static final class WornTireSimIO implements DrivetrainIO {
    final SwerveDriveKinematics kinematics;
    final double trueRadiusRatio;
    final SwerveModulePosition[] positions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    final SwerveModuleState[] states = {
      new SwerveModuleState(),
      new SwerveModuleState(),
      new SwerveModuleState(),
      new SwerveModuleState()
    };
    Rotation2d yaw = Rotation2d.kZero;
    double lastSteerVolts = Double.NaN;

    WornTireSimIO(SwerveChassisConfig cfg, double trueRadiusRatio) {
      this.kinematics = new SwerveDriveKinematics(cfg.profile.moduleLocations());
      this.trueRadiusRatio = trueRadiusRatio;
    }

    @Override
    public void readInputs(Inputs out) {
      for (int i = 0; i < 4; i++) {
        out.modulePositions[i] =
            new SwerveModulePosition(positions[i].distanceMeters, positions[i].angle);
        out.moduleStates[i] =
            new SwerveModuleState(states[i].speedMetersPerSecond, states[i].angle);
        out.driveStatorCurrentsA[i] = 0.0;
        out.driveSupplyCurrentsA[i] = 0.0;
        out.driveVoltagesV[i] = 0.0;
        out.turnVoltagesV[i] = Double.isFinite(lastSteerVolts) ? lastSteerVolts : 0.0;
        out.turnVelocitiesRadPerSec[i] = 0.0;
        out.usesTorqueCurrentControl[i] = true;
      }
      out.yaw = yaw;
      out.gyroOmegaRadPerSec =
          kinematics.toChassisSpeeds(states).omegaRadiansPerSecond * trueRadiusRatio;
      out.linearAccelRobot = new Translation2d();
      out.batteryVoltageV = 12.2;
      out.odometrySamples.clear();
    }

    @Override
    public void setModuleCommands(ModuleCommand[] commands, boolean forceAngleAndBrake) {
      for (int i = 0; i < 4; i++) {
        states[i] =
            new SwerveModuleState(
                commands[i].targetState().speedMetersPerSecond, commands[i].targetState().angle);
      }
    }

    void advance(double dt) {
      for (int i = 0; i < 4; i++) {
        positions[i] =
            new SwerveModulePosition(
                positions[i].distanceMeters + states[i].speedMetersPerSecond * dt, states[i].angle);
      }
      // Physical robot rotates proportionally to true tire radius (smaller worn tire -> less yaw).
      double trueOmega = kinematics.toChassisSpeeds(states).omegaRadiansPerSecond * trueRadiusRatio;
      yaw = yaw.plus(Rotation2d.fromRadians(trueOmega * dt));
    }

    @Override
    public void setVoltageDriveStraight(double volts) {}

    @Override
    public void setVoltageTurn(double volts) {
      lastSteerVolts = volts;
    }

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
  void recoversFourPercentWornWheelRadiusWithinOnePercentAndRoutesSteerVoltage() {
    double nominalDiameterM = Units.inchesToMeters(4.0);
    double nominalRadiusM = nominalDiameterM * 0.5;
    double trueRadiusRatio = 0.96; // 4% tread wear.
    double expectedRadiusM = nominalRadiusM * trueRadiusRatio;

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
                nominalDiameterM)
            .massKg(60.0)
            .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
            .currentLimitsAmps(120.0, 60.0)
            .modules(
                new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                new ModuleWiring("Back Right", 6, 5, 10, 0.0))
            .build();
    WornTireSimIO io = new WornTireSimIO(cfg, trueRadiusRatio);
    double[] now = {1.0};
    try (SwerveChassis chassis = new SwerveChassis(cfg, io, () -> now[0], () -> true)) {
      WheelRadiusCharacterizationCommand cmd =
          new WheelRadiusCharacterizationCommand(chassis, 1.2, 0.8, () -> now[0]);
      chassis.periodic();
      cmd.initialize();

      for (int i = 0; i < 300; i++) {
        now[0] += 0.02;
        io.advance(0.02);
        chassis.periodic();
        cmd.execute();
        chassis.flushOutputs();
      }

      assertTrue(cmd.hasReliableEstimate());
      double relErr =
          Math.abs(cmd.getEstimatedWheelRadiusMeters() - expectedRadiusM) / expectedRadiusM;
      assertTrue(relErr < 0.01, "expected <1% radius error, got " + (relErr * 100.0) + "%");
      assertEquals(
          cmd.getEstimatedWheelRadiusMeters(),
          logSink.doubles.get("/Swerve/Characterization/WheelRadiusMeters"),
          1e-9);

      chassis.steerSysIdVoltage(3.5);
      assertEquals(3.5, io.lastSteerVolts, 1e-9);
    }
  }
}
