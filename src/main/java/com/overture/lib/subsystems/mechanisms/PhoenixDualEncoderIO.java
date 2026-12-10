// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.mechanisms;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.overture.lib.sensors.OverCANCoder;
import java.util.Objects;
import org.wpilib.units.measure.Angle;

/**
 * Production Phoenix 6 implementation of {@link DualEncoderIO} backed by two {@link OverCANCoder}
 * absolute encoders refreshed in a single batched CAN call.
 */
final class PhoenixDualEncoderIO implements DualEncoderIO {
  private static final double kUpdateHz = 50.0;

  private final OverCANCoder encoder1;
  private final OverCANCoder encoder2;
  private final StatusSignal<Angle> encoder1Signal;
  private final StatusSignal<Angle> encoder2Signal;
  private final BaseStatusSignal[] batchedSignals;

  /**
   * Constructs both absolute CANcoders on {@code canBus} and prepares batched status reads.
   *
   * @param config dual-encoder gear and CANcoder wiring configuration
   * @param canBus CAN bus hosting both CANcoders
   */
  PhoenixDualEncoderIO(DualEncoderConfig config, CANBus canBus) {
    Objects.requireNonNull(config, "config");
    Objects.requireNonNull(canBus, "canBus");
    this.encoder1 = new OverCANCoder(config.encoder1(), canBus);
    this.encoder2 = new OverCANCoder(config.encoder2(), canBus);
    this.encoder1Signal = encoder1.getAbsolutePosition(false);
    this.encoder2Signal = encoder2.getAbsolutePosition(false);
    BaseStatusSignal.setUpdateFrequencyForAll(kUpdateHz, encoder1Signal, encoder2Signal);
    this.batchedSignals = new BaseStatusSignal[] {encoder1Signal, encoder2Signal};
    BaseStatusSignal.refreshAll(batchedSignals);
  }

  @Override
  public void updateInputs(Inputs inputs) {
    BaseStatusSignal.refreshAll(batchedSignals);
    encoder1.updateConnectionAlert();
    encoder2.updateConnectionAlert();
    inputs.encoder1Connected = encoder1.isConnected();
    inputs.encoder2Connected = encoder2.isConnected();
    inputs.encoder1Degrees =
        DualEncoderMath.normalizeDegrees360(
            MechanismMath.rotationsToDegrees(encoder1Signal.getValueAsDouble()));
    inputs.encoder2Degrees =
        DualEncoderMath.normalizeDegrees360(
            MechanismMath.rotationsToDegrees(encoder2Signal.getValueAsDouble()));
  }

  @Override
  public void close() {
    encoder1.close();
    encoder2.close();
  }
}
