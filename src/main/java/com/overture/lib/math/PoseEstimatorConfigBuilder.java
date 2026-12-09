// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.math;

import com.overture.lib.math.PoseEstimatorConfigGroups.CameraOffsetBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.GateBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.ImuBlendBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.InitBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.OdometryBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.SlipBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.TiltBuilder;
import com.overture.lib.math.PoseEstimatorConfigGroups.VisionBuilder;
import java.util.Arrays;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Fluent grouped builder for {@link SlipAwarePoseEstimator.Config}. Obtain an instance via {@link
 * SlipAwarePoseEstimator.Config#builder()} or {@link SlipAwarePoseEstimator.Config#toBuilder()}.
 */
public final class PoseEstimatorConfigBuilder {
  private final double[] doubles;
  private final int[] ints;
  private final boolean[] bools;

  /** Creates a builder seeded with simulation-tuned defaults. */
  PoseEstimatorConfigBuilder() {
    this.doubles = PoseEstimatorParam.defaultDoubles();
    this.ints = PoseEstimatorParam.defaultInts();
    this.bools = PoseEstimatorParam.defaultBools();
  }

  /** Creates a builder seeded with values from {@code source}. */
  PoseEstimatorConfigBuilder(double[] doubles, int[] ints, boolean[] bools) {
    this.doubles = Arrays.copyOf(doubles, doubles.length);
    this.ints = Arrays.copyOf(ints, ints.length);
    this.bools = Arrays.copyOf(bools, bools.length);
  }

  /**
   * Customizes construction and reset priors.
   *
   * @param customizer callback configuring {@link InitBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder init(Consumer<InitBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new InitBuilder(doubles, ints));
    return this;
  }

  /**
   * Customizes wheel and gyro odometry process noise.
   *
   * @param customizer callback configuring {@link OdometryBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder odometry(Consumer<OdometryBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new OdometryBuilder(doubles));
    return this;
  }

  /**
   * Customizes chassis-tilt de-weighting and disabled odometry noise scaling.
   *
   * @param customizer callback configuring {@link TiltBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder tilt(Consumer<TiltBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new TiltBuilder(doubles));
    return this;
  }

  /**
   * Customizes slip-detection thresholds and covariance inflation gains.
   *
   * @param customizer callback configuring {@link SlipBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder slip(Consumer<SlipBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new SlipBuilder(doubles));
    return this;
  }

  /**
   * Customizes optional integrated IMU velocity blending.
   *
   * @param customizer callback configuring {@link ImuBlendBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder imuBlend(Consumer<ImuBlendBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new ImuBlendBuilder(doubles, bools));
    return this;
  }

  /**
   * Customizes anisotropic vision measurement noise and single-tag range cutoff.
   *
   * @param customizer callback configuring {@link VisionBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder vision(Consumer<VisionBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new VisionBuilder(doubles));
    return this;
  }

  /**
   * Customizes Mahalanobis/Euclidean outlier gates and post-crash recovery.
   *
   * @param customizer callback configuring {@link GateBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder gates(Consumer<GateBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer").accept(new GateBuilder(doubles, ints));
    return this;
  }

  /**
   * Customizes online per-camera mounting offset learning and clamps.
   *
   * @param customizer callback configuring {@link CameraOffsetBuilder}
   * @return this builder
   */
  public PoseEstimatorConfigBuilder cameraOffsets(Consumer<CameraOffsetBuilder> customizer) {
    Objects.requireNonNull(customizer, "customizer")
        .accept(new CameraOffsetBuilder(doubles, bools));
    return this;
  }

  /**
   * Validates all bounds and cross-field invariants and returns an immutable {@link
   * SlipAwarePoseEstimator.Config}.
   *
   * @return validated estimator configuration
   */
  public SlipAwarePoseEstimator.Config build() {
    return new SlipAwarePoseEstimator.Config(
        Arrays.copyOf(doubles, doubles.length),
        Arrays.copyOf(ints, ints.length),
        Arrays.copyOf(bools, bools.length));
  }
}
