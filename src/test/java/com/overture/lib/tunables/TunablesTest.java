// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.tunables;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Direct behavioral tests for {@link Tunables} across the {@link TunableBackend} seam using {@link
 * MockTunableBackend}.
 */
class TunablesTest {
  private MockTunableBackend backend;

  @BeforeEach
  void setUp() {
    Tunables.reset();
    backend = new MockTunableBackend();
    Tunables.registerBackend("", backend);
  }

  @AfterEach
  void tearDown() {
    Tunables.reset();
  }

  @Test
  void addDoubleSyncsBothDirectionsAndCleansUpOnClose() {
    TunableDouble gain = Tunables.addDouble("Shooter/Gain/", 1.5);
    assertEquals(1.5, backend.getDouble("/Shooter/Gain"));

    backend.setDouble("/Shooter/Gain", 2.75);
    Tunables.update();
    assertEquals(2.75, gain.get(), 1e-12);

    gain.set(3.25);
    Tunables.update();
    assertEquals(3.25, backend.getDouble("/Shooter/Gain"), 1e-12);

    gain.close();
    assertNull(backend.getTunable("/Shooter/Gain"));
  }

  @Test
  void complexTunableSupportsNestedTablesTypesAlwaysGetAndReadOnlyEntries() {
    final class SampleSubsystem implements ComplexTunable {
      double speed = 1.0;
      boolean enabled = true;
      int mode = 2;
      double liveReadout = 0.0;

      @Override
      public String getTunableType() {
        return "SampleSubsystem";
      }

      @Override
      public void publishTunable(TunableTable table) {
        table.publishDouble(
            "Speed", () -> speed, v -> speed = Math.max(0.0, v), TunableConfig.of());
        TunableTable nested = table.getTable("Sub");
        nested.publishBoolean("Enabled", () -> enabled, v -> enabled = v, TunableConfig.of());
        nested.publishInt("Mode", () -> mode, v -> mode = v, TunableConfig.of());
        nested.publishDouble(
            "Readout",
            () -> liveReadout,
            null,
            TunableConfig.of(TunableOption.IMMUTABLE, TunableOption.ALWAYS_GET));
      }
    }

    SampleSubsystem sub = new SampleSubsystem();
    assertTrue(Tunables.publish("/Sample", sub));

    // Dashboard writes apply clamped values and snap back to Java getters.
    backend.setDouble("/Sample/Speed", -4.0);
    backend.setBoolean("/Sample/Sub/Enabled", false);
    backend.setInt("/Sample/Sub/Mode", 5);
    backend.setDouble("/Sample/Sub/Readout", 99.0);
    Tunables.update();

    assertEquals(0.0, sub.speed, 1e-12);
    assertEquals(0.0, backend.getDouble("/Sample/Speed"), 1e-12);
    assertFalse(sub.enabled);
    assertEquals(5, sub.mode);
    // Immutable entry rejects external dashboard write and snaps back to getter.
    assertEquals(0.0, backend.getDouble("/Sample/Sub/Readout"), 1e-12);

    // ALWAYS_GET pushes updated Java readout without explicit markChildChanged.
    sub.liveReadout = 7.5;
    Tunables.update();
    assertEquals(7.5, backend.getDouble("/Sample/Sub/Readout"), 1e-12);

    // Explicit child change notification pushes GET_ON_CHANGE entries.
    sub.speed = 4.2;
    sub.setChildTunableChanged("Speed");
    Tunables.update();
    assertEquals(4.2, backend.getDouble("/Sample/Speed"), 1e-12);

    // Removing by owner cleans up every entry published by that object.
    Tunables.remove(sub);
    assertNull(backend.getTunable("/Sample/Speed"));
    assertNull(backend.getTunable("/Sample/Sub/Enabled"));
    assertNull(backend.getTunable("/Sample/Sub/Mode"));
    assertNull(backend.getTunable("/Sample/Sub/Readout"));
  }

  @Test
  void republishingAtSameRootReplacesOldEntriesAndPrefixRemovalIsScoped() {
    ComplexTunable first =
        new ComplexTunable() {
          @Override
          public String getTunableType() {
            return "First";
          }

          @Override
          public void publishTunable(TunableTable table) {
            table.publishDouble("OldKey", () -> 1.0, null, TunableConfig.of());
          }
        };
    ComplexTunable second =
        new ComplexTunable() {
          @Override
          public String getTunableType() {
            return "Second";
          }

          @Override
          public void publishTunable(TunableTable table) {
            table.publishDouble("NewKey", () -> 2.0, null, TunableConfig.of());
          }
        };

    Tunables.publish("/Root", first);
    Tunables.addDouble("/RootExtra/Keep", 9.0);
    assertNotNull(backend.getTunable("/Root/OldKey"));

    // Republishing under /Root removes /Root/OldKey without touching /RootExtra/Keep.
    Tunables.publish("/Root", second);
    assertNull(backend.getTunable("/Root/OldKey"));
    assertEquals(2.0, backend.getDouble("/Root/NewKey"), 1e-12);
    assertEquals(9.0, backend.getDouble("/RootExtra/Keep"), 1e-12);

    // Path prefix removal removes only /Root/*, leaving /RootExtra/Keep intact.
    Tunables.remove("/Root");
    assertNull(backend.getTunable("/Root/NewKey"));
    assertNotNull(backend.getTunable("/RootExtra/Keep"));
  }
}
