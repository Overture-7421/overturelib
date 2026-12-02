// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

/** Synchronization options for published tunable entries. */
public enum TunableOption {
  /** Pushes the Java getter value on registration and when explicitly marked changed. */
  GET_ON_CHANGE,
  /** Pushes the Java getter value on every {@link TunableRegistry#update()} tick. */
  ALWAYS_GET,
  /** Marks the entry read-only so external dashboard edits are ignored. */
  IMMUTABLE,
  /** Resets the published entry back to the getter value immediately after handling a write. */
  ROBUST
}
