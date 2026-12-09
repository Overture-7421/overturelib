// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.testing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;

/**
 * Shared CSV golden-file recorder and comparator for behavior-preserving refactor verification.
 *
 * <p>Run tests with environment variable {@code UPDATE_GOLDEN=1} to record golden files under
 * {@code src/test/resources/golden/}. Normal test runs compare every numeric cell within {@code
 * tolerance} and every non-numeric cell for exact string equality.
 */
public final class GoldenAssertions {
  private static final Path kGoldenDir = Path.of("src", "test", "resources", "golden");

  private GoldenAssertions() {}

  /**
   * Formats a double with full IEEE-754 round-trip precision in {@link Locale#ROOT}.
   *
   * @param value finite or non-finite double value
   * @return string representation
   */
  public static String fmt(double value) {
    if (Double.isNaN(value)) {
      return "NaN";
    }
    if (Double.isInfinite(value)) {
      return value > 0 ? "Infinity" : "-Infinity";
    }
    // Canonicalize -0.0 to 0.0 so trivial sign-of-zero refactors do not trip diffs.
    double clean = value == 0.0 ? 0.0 : value;
    return String.format(Locale.ROOT, "%.17g", clean);
  }

  /**
   * Records or compares {@code actualLines} against {@code src/test/resources/golden/<name>}.
   *
   * @param fileName golden file name (e.g. {@code "pose_estimator_golden.csv"})
   * @param actualLines header + CSV data rows produced by the test
   * @param numericTolerance maximum allowed absolute difference for numeric cells
   */
  public static void assertMatchesGolden(
      String fileName, List<String> actualLines, double numericTolerance) {
    if ("1".equals(System.getenv("UPDATE_GOLDEN"))) {
      try {
        Files.createDirectories(kGoldenDir);
        String content = String.join("\n", actualLines) + "\n";
        Files.writeString(kGoldenDir.resolve(fileName), content, StandardCharsets.UTF_8);
      } catch (IOException e) {
        throw new RuntimeException("Failed writing golden file " + fileName, e);
      }
      return;
    }

    List<String> expectedLines = readResourceLines("/golden/" + fileName);
    assertEquals(
        expectedLines.size(), actualLines.size(), "Row count mismatch for golden file " + fileName);

    for (int row = 0; row < expectedLines.size(); row++) {
      String expLine = expectedLines.get(row);
      String actLine = actualLines.get(row);
      if (row == 0) {
        assertEquals(expLine, actLine, "Header mismatch in " + fileName);
        continue;
      }
      String[] expCells = expLine.split(",", -1);
      String[] actCells = actLine.split(",", -1);
      assertEquals(
          expCells.length, actCells.length, "Column count mismatch in " + fileName + " row " + row);
      for (int col = 0; col < expCells.length; col++) {
        String e = expCells[col];
        String a = actCells[col];
        if (e.equals(a)) {
          continue;
        }
        Double eNum = tryParseDouble(e);
        Double aNum = tryParseDouble(a);
        if (eNum != null && aNum != null) {
          if (Double.isNaN(eNum) && Double.isNaN(aNum)) {
            continue;
          }
          if (Double.isInfinite(eNum) && eNum.equals(aNum)) {
            continue;
          }
          double diff = Math.abs(eNum - aNum);
          if (diff > numericTolerance) {
            fail(
                String.format(
                    Locale.ROOT,
                    "%s row %d col %d (%s): expected %s, actual %s (diff=%.3e > %.3e)",
                    fileName,
                    row,
                    col,
                    expectedLines.get(0).split(",", -1)[col],
                    e,
                    a,
                    diff,
                    numericTolerance));
          }
        } else {
          assertEquals(e, a, fileName + " row " + row + " col " + col);
        }
      }
    }
  }

  private static List<String> readResourceLines(String resourcePath) {
    try (InputStream in = GoldenAssertions.class.getResourceAsStream(resourcePath)) {
      assertNotNull(
          in, "Missing golden resource " + resourcePath + " (run once with UPDATE_GOLDEN=1)");
      String text = new String(in.readAllBytes(), StandardCharsets.UTF_8);
      return text.replace("\r\n", "\n").lines().filter(l -> !l.isEmpty()).toList();
    } catch (IOException e) {
      throw new RuntimeException("Failed reading golden resource " + resourcePath, e);
    }
  }

  private static Double tryParseDouble(String s) {
    if ("true".equals(s) || "false".equals(s)) {
      return null;
    }
    try {
      return Double.parseDouble(s);
    } catch (NumberFormatException ex) {
      return null;
    }
  }
}
