// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import java.util.ArrayList;
import java.util.List;

/** Deterministic in-memory {@link MechanismIO} fake for JUnit tests without Phoenix natives. */
final class InMemoryMechanismIO implements MechanismIO {
  enum Mode {
    NONE,
    VOLTAGE,
    VOLTAGE_IGNORE_SOFT_LIMITS,
    POSITION,
    MOTION_MAGIC_POSITION,
    DYNAMIC_MOTION_MAGIC_POSITION,
    VELOCITY,
    MOTION_MAGIC_VELOCITY
  }

  private final int motorCount;
  double positionUnits = 0.0;
  double velocityUnitsPerSec = 0.0;
  double appliedVolts = 0.0;
  double totalSupplyCurrentAmps = 0.0;
  double maxStatorCurrentAmps = 0.0;
  double maxTempCelsius = 25.0;
  boolean leaderConnected = true;
  boolean allFollowersConnected = true;
  boolean absoluteEncoderConnected = true;
  double absoluteEncoderPositionUnits = Double.NaN;

  Mode lastMode = Mode.NONE;
  double lastCommandValue = 0.0;
  double lastVelocityFF = 0.0;
  double lastArbitraryFF = 0.0;
  double lastDynamicCruise = 0.0;
  double lastDynamicAccel = 0.0;
  double lastDynamicJerk = 0.0;
  double lastSupplyLimitPerMotorAmps = Double.NaN;
  boolean lastNeutralCoast = false;
  int updateInputsCalls = 0;
  final List<Double> appliedSupplyLimitsPerMotor = new ArrayList<>();
  final List<Boolean> coastTransitions = new ArrayList<>();
  boolean closed = false;

  InMemoryMechanismIO(int motorCount) {
    this.motorCount = motorCount;
  }

  @Override
  public void updateInputs(Inputs inputs) {
    updateInputsCalls++;
    inputs.positionMechanismUnits = positionUnits;
    inputs.velocityMechanismUnitsPerSec = velocityUnitsPerSec;
    inputs.appliedVolts = appliedVolts;
    inputs.totalSupplyCurrentAmps = totalSupplyCurrentAmps;
    inputs.maxStatorCurrentAmps = maxStatorCurrentAmps;
    inputs.maxTempCelsius = maxTempCelsius;
    inputs.leaderConnected = leaderConnected;
    inputs.allFollowersConnected = allFollowersConnected;
    inputs.absoluteEncoderConnected = absoluteEncoderConnected;
    inputs.absoluteEncoderPositionUnits = absoluteEncoderPositionUnits;
  }

  @Override
  public void setVoltage(double volts) {
    lastMode = Mode.VOLTAGE;
    lastCommandValue = volts;
    appliedVolts = volts;
  }

  @Override
  public void setVoltageIgnoringSoftLimits(double volts) {
    lastMode = Mode.VOLTAGE_IGNORE_SOFT_LIMITS;
    lastCommandValue = volts;
    appliedVolts = volts;
  }

  @Override
  public void setPosition(
      double mechanismUnits, double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    lastMode = Mode.POSITION;
    lastCommandValue = mechanismUnits;
    lastVelocityFF = velocityUnitsPerSec;
    lastArbitraryFF = arbitraryFeedForwardVolts;
  }

  @Override
  public void setMotionMagicPosition(double mechanismUnits, double arbitraryFeedForwardVolts) {
    lastMode = Mode.MOTION_MAGIC_POSITION;
    lastCommandValue = mechanismUnits;
    lastVelocityFF = 0.0;
    lastArbitraryFF = arbitraryFeedForwardVolts;
  }

  @Override
  public void setDynamicMotionMagicPosition(
      double mechanismUnits,
      double cruiseVelocityUnitsPerSec,
      double accelerationUnitsPerSec2,
      double jerkUnitsPerSec3,
      double arbitraryFeedForwardVolts) {
    lastMode = Mode.DYNAMIC_MOTION_MAGIC_POSITION;
    lastCommandValue = mechanismUnits;
    lastDynamicCruise = cruiseVelocityUnitsPerSec;
    lastDynamicAccel = accelerationUnitsPerSec2;
    lastDynamicJerk = jerkUnitsPerSec3;
    lastArbitraryFF = arbitraryFeedForwardVolts;
  }

  @Override
  public void setVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    lastMode = Mode.VELOCITY;
    lastCommandValue = velocityUnitsPerSec;
    lastArbitraryFF = arbitraryFeedForwardVolts;
  }

  @Override
  public void setMotionMagicVelocity(double velocityUnitsPerSec, double arbitraryFeedForwardVolts) {
    lastMode = Mode.MOTION_MAGIC_VELOCITY;
    lastCommandValue = velocityUnitsPerSec;
    lastArbitraryFF = arbitraryFeedForwardVolts;
  }

  @Override
  public void setSensorPosition(double mechanismUnits) {
    positionUnits = mechanismUnits;
  }

  @Override
  public void setSupplyCurrentLimitPerMotorAmps(double perMotorAmps) {
    lastSupplyLimitPerMotorAmps = perMotorAmps;
    appliedSupplyLimitsPerMotor.add(perMotorAmps);
  }

  @Override
  public void setNeutralCoast(boolean coast) {
    lastNeutralCoast = coast;
    coastTransitions.add(coast);
  }

  @Override
  public int getMotorCount() {
    return motorCount;
  }

  @Override
  public void close() {
    closed = true;
  }
}
