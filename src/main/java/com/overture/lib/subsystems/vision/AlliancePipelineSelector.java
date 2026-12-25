// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.vision;

import java.util.OptionalInt;

/**
 * Package-private change-detecting selector mapping alliance color to a configured Limelight
 * pipeline index so NetworkTables writes occur only on startup or alliance change.
 */
final class AlliancePipelineSelector {
  private final Integer bluePipeline;
  private final Integer redPipeline;
  private int lastAppliedPipeline = -1;

  /**
   * Creates an alliance pipeline selector; pass {@code null} for either index to leave pipeline
   * switching disabled.
   *
   * @param bluePipeline Limelight pipeline index for Blue alliance (nullable)
   * @param redPipeline Limelight pipeline index for Red alliance (nullable)
   */
  AlliancePipelineSelector(Integer bluePipeline, Integer redPipeline) {
    this.bluePipeline = bluePipeline;
    this.redPipeline = redPipeline;
  }

  /**
   * Returns {@code true} when both blue and red alliance pipeline indices are configured.
   *
   * @return {@code true} if alliance-based pipeline selection is active
   */
  boolean isConfigured() {
    return bluePipeline != null && redPipeline != null;
  }

  /**
   * Computes the pipeline index to push for {@code redAlliance}, or {@link OptionalInt#empty()} if
   * unconfigured or already applied.
   *
   * @param redAlliance {@code true} when currently assigned to the Red alliance
   * @return pipeline index to apply, or empty if no update is needed
   */
  OptionalInt nextPipelineToApply(boolean redAlliance) {
    if (!isConfigured()) {
      return OptionalInt.empty();
    }
    int desired = redAlliance ? redPipeline : bluePipeline;
    if (desired == lastAppliedPipeline) {
      return OptionalInt.empty();
    }
    lastAppliedPipeline = desired;
    return OptionalInt.of(desired);
  }
}
