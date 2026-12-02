// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Primitive boolean consumer avoiding autoboxing on tunable callbacks. */
@FunctionalInterface
public interface BooleanConsumer {
  /**
   * Accepts a boolean value.
   *
   * @param value updated boolean value
   */
  void accept(boolean value);
}
