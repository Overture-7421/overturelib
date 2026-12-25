// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.testing;

import static org.junit.jupiter.api.Assertions.fail;

import com.sun.source.tree.AnnotationTree;
import com.sun.source.tree.ClassTree;
import com.sun.source.tree.CompilationUnitTree;
import com.sun.source.tree.ImportTree;
import com.sun.source.tree.MemberSelectTree;
import com.sun.source.tree.MethodInvocationTree;
import com.sun.source.tree.MethodTree;
import com.sun.source.tree.Tree;
import com.sun.source.tree.VariableTree;
import com.sun.source.util.JavacTask;
import com.sun.source.util.SourcePositions;
import com.sun.source.util.TreePathScanner;
import com.sun.source.util.Trees;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.stream.Stream;
import javax.lang.model.element.Modifier;
import javax.tools.Diagnostic;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.Test;

/**
 * Hard readability, documentation, and math-abstraction gate for {@code src/main/java}.
 *
 * <p>Enforces every rule in section 3A of the architecture plan with zero exceptions (excluding
 * only vendored {@code LimelightHelpers.java}):
 *
 * <ol>
 *   <li>Every non-override method and explicit constructor of any visibility has Javadoc.
 *   <li>Every source file has at most {@value #kMaxFileCodeLines} code lines and every method at
 *       most {@value #kMaxMethodCodeLines} code lines (blank lines and comments excluded).
 *   <li>Every {@code *Math} class (and {@code Mat3}) is a stateless {@code final} utility class
 *       importing only {@code java.*}, WPILib math/units types, and pure math helpers.
 *   <li>Transcendental {@code Math.*} calls occur only inside {@code *Math} classes or {@code
 *       Mat3}.
 * </ol>
 */
class LibraryRulesTest {
  private static final Path kMainSourceRoot = Path.of("src", "main", "java");
  private static final int kMaxFileCodeLines = 500;
  private static final int kMaxMethodCodeLines = 40;
  private static final Set<String> kExcludedFiles = Set.of("LimelightHelpers.java");
  private static final Set<String> kRestrictedMathCalls =
      Set.of(
          "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sqrt", "pow", "exp", "log",
          "hypot", "cbrt");
  private static final List<String> kForbiddenMathImportPrefixes =
      List.of(
          "com.ctre.",
          "org.photonvision.",
          "org.wpilib.command",
          "org.wpilib.driverstation",
          "org.wpilib.framework",
          "org.wpilib.hardware",
          "org.wpilib.networktables",
          "org.wpilib.preferences",
          "org.wpilib.simulation",
          "org.wpilib.system",
          "org.wpilib.tunable",
          "org.wpilib.datalog",
          "edu.wpi.first.wpilibj",
          "edu.wpi.first.networktables",
          "edu.wpi.first.hal",
          "com.overture.lib.utils.Logging",
          "com.overture.lib.robots",
          "com.overture.lib.sensors",
          "com.overture.lib.motorcontrollers",
          "com.overture.lib.gamepads",
          "com.overture.lib.subsystems.vision",
          "com.overture.lib.subsystems.leds",
          "com.overture.lib.tunables");

  @Test
  void allLibrarySourcesSatisfyReadabilityDocumentationAndMathPurityRules() throws IOException {
    List<Path> files;
    try (Stream<Path> walk = Files.walk(kMainSourceRoot)) {
      files =
          walk.filter(p -> p.toString().endsWith(".java"))
              .filter(p -> !kExcludedFiles.contains(p.getFileName().toString()))
              .sorted()
              .toList();
    }

    JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
    List<String> violations = new ArrayList<>();

    Path absRoot = kMainSourceRoot.toAbsolutePath().normalize();
    try (StandardJavaFileManager fm =
        compiler.getStandardFileManager(null, null, StandardCharsets.UTF_8)) {
      Iterable<? extends JavaFileObject> units = fm.getJavaFileObjectsFromPaths(files);
      JavacTask task = (JavacTask) compiler.getTask(null, fm, null, List.of(), null, units);
      SourcePositions positions = Trees.instance(task).getSourcePositions();
      Iterable<? extends CompilationUnitTree> parsed = task.parse();

      for (CompilationUnitTree cu : parsed) {
        Path file = Path.of(cu.getSourceFile().toUri()).toAbsolutePath().normalize();
        String rel = absRoot.relativize(file).toString().replace('\\', '/');
        String source = Files.readString(file, StandardCharsets.UTF_8);
        boolean[] codeLineFlags = computeCodeLineFlags(source);

        checkAscii(rel, source, violations);
        checkFileLineCap(rel, codeLineFlags, violations);
        checkCompilationUnit(rel, cu, source, codeLineFlags, positions, violations);
      }
    }

    if (!violations.isEmpty()) {
      fail(
          "LibraryRulesTest found "
              + violations.size()
              + " violation(s):\n"
              + String.join("\n", violations));
    }
  }

  private static void checkAscii(String rel, String source, List<String> violations) {
    for (int i = 0; i < source.length(); i++) {
      if (source.charAt(i) > 127) {
        int line = lineNumberAt(source, i);
        violations.add(
            rel
                + ":"
                + line
                + " [ASCII] non-ASCII character U+"
                + Integer.toHexString(source.charAt(i)));
        return;
      }
    }
  }

  private static void checkFileLineCap(String rel, boolean[] codeFlags, List<String> violations) {
    int count = 0;
    for (boolean isCode : codeFlags) {
      if (isCode) {
        count++;
      }
    }
    if (count > kMaxFileCodeLines) {
      violations.add(rel + " [FILE_CAP] " + count + " code lines exceeds max " + kMaxFileCodeLines);
    }
  }

  private static void checkCompilationUnit(
      String rel,
      CompilationUnitTree cu,
      String source,
      boolean[] codeFlags,
      SourcePositions positions,
      List<String> violations) {
    String baseName = Path.of(rel).getFileName().toString().replace(".java", "");
    boolean isMathHelper = isMathHelperName(baseName);

    if (isMathHelper) {
      for (ImportTree imp : cu.getImports()) {
        String target = imp.getQualifiedIdentifier().toString();
        for (String forbidden : kForbiddenMathImportPrefixes) {
          if (target.startsWith(forbidden)) {
            long pos = positions.getStartPosition(cu, imp);
            violations.add(
                rel
                    + ":"
                    + lineNumberAt(source, (int) pos)
                    + " [MATH_IMPORT] *Math helper must not import "
                    + target);
          }
        }
      }
    }

    new TreePathScanner<Void, Void>() {
      private int classDepth = 0;

      @Override
      public Void visitClass(ClassTree node, Void unused) {
        boolean isTopLevel = classDepth == 0;
        if (isTopLevel && isMathHelper) {
          checkTopLevelMathClass(rel, node, violations);
        }
        long start = positions.getStartPosition(cu, node);
        if (start != Diagnostic.NOPOS && !node.getSimpleName().isEmpty()) {
          if (!hasPrecedingJavadoc(source, (int) start)) {
            int startLine = lineNumberAt(source, (int) start);
            violations.add(
                rel
                    + ":"
                    + startLine
                    + " [JAVADOC] missing Javadoc on type "
                    + node.getSimpleName());
          }
        }
        classDepth++;
        try {
          return super.visitClass(node, unused);
        } finally {
          classDepth--;
        }
      }

      @Override
      public Void visitMethod(MethodTree node, Void unused) {
        long start = positions.getStartPosition(cu, node);
        long end = positions.getEndPosition(cu, node);
        if (start != Diagnostic.NOPOS && end != Diagnostic.NOPOS && end > start) {
          int startLine = lineNumberAt(source, (int) start);
          int endLine = lineNumberAt(source, (int) end - 1);
          int methodCodeLines = countCodeLines(codeFlags, startLine, endLine);
          if (methodCodeLines > kMaxMethodCodeLines) {
            violations.add(
                rel
                    + ":"
                    + startLine
                    + " [METHOD_CAP] "
                    + node.getName()
                    + "() has "
                    + methodCodeLines
                    + " code lines (max "
                    + kMaxMethodCodeLines
                    + ")");
          }
          if (!hasOverrideAnnotation(node)) {
            if (!hasPrecedingJavadoc(source, (int) start)) {
              violations.add(
                  rel + ":" + startLine + " [JAVADOC] missing Javadoc on " + node.getName() + "()");
            }
          }
        }
        return super.visitMethod(node, unused);
      }

      @Override
      public Void visitMethodInvocation(MethodInvocationTree node, Void unused) {
        if (!isMathHelper && node.getMethodSelect() instanceof MemberSelectTree sel) {
          String expr = sel.getExpression().toString();
          String name = sel.getIdentifier().toString();
          if (("Math".equals(expr) || "java.lang.Math".equals(expr))
              && kRestrictedMathCalls.contains(name)) {
            long pos = positions.getStartPosition(cu, node);
            violations.add(
                rel
                    + ":"
                    + lineNumberAt(source, (int) pos)
                    + " [MATH_CALL] Math."
                    + name
                    + "() must live in a *Math helper");
          }
        }
        return super.visitMethodInvocation(node, unused);
      }
    }.scan(cu, null);
  }

  private static void checkTopLevelMathClass(String rel, ClassTree node, List<String> violations) {
    if (!node.getModifiers().getFlags().contains(Modifier.FINAL)) {
      violations.add(rel + " [MATH_CLASS] " + node.getSimpleName() + " must be final");
    }
    for (Tree member : node.getMembers()) {
      if (member instanceof VariableTree field
          && !field.getModifiers().getFlags().contains(Modifier.STATIC)) {
        violations.add(
            rel
                + " [MATH_STATE] *Math helper "
                + node.getSimpleName()
                + " must be stateless (non-static field: "
                + field.getName()
                + ")");
      }
    }
  }

  private static boolean isMathHelperName(String className) {
    return className.endsWith("Math") || "Mat3".equals(className);
  }

  private static boolean isSyntheticPrivateUtilityCtor(MethodTree node, boolean isMathHelper) {
    return isMathHelper
        && "<init>".contentEquals(node.getName())
        && node.getModifiers().getFlags().contains(Modifier.PRIVATE)
        && node.getParameters().isEmpty()
        && node.getBody() != null
        && node.getBody().getStatements().isEmpty();
  }

  private static boolean hasOverrideAnnotation(MethodTree node) {
    for (AnnotationTree ann : node.getModifiers().getAnnotations()) {
      String type = ann.getAnnotationType().toString();
      if ("Override".equals(type) || "java.lang.Override".equals(type)) {
        return true;
      }
    }
    return false;
  }

  private static boolean hasPrecedingJavadoc(String source, int methodStartOffset) {
    int i = methodStartOffset - 1;
    while (i >= 0 && Character.isWhitespace(source.charAt(i))) {
      i--;
    }
    if (i < 4 || source.charAt(i) != '/' || source.charAt(i - 1) != '*') {
      return false;
    }
    int open = source.lastIndexOf("/*", i - 2);
    if (open < 0 || open + 2 >= i) {
      return false;
    }
    return source.charAt(open + 2) == '*' && (open + 3 >= i || source.charAt(open + 3) != '*');
  }

  private static boolean[] computeCodeLineFlags(String source) {
    String[] lines = source.replace("\r\n", "\n").split("\n", -1);
    boolean[] flags = new boolean[lines.length];
    boolean inBlockComment = false;
    for (int i = 0; i < lines.length; i++) {
      String line = lines[i];
      StringBuilder code = new StringBuilder();
      int idx = 0;
      while (idx < line.length()) {
        if (inBlockComment) {
          int close = line.indexOf("*/", idx);
          if (close < 0) {
            break;
          }
          inBlockComment = false;
          idx = close + 2;
        } else if (idx + 1 < line.length()
            && line.charAt(idx) == '/'
            && line.charAt(idx + 1) == '/') {
          break;
        } else if (idx + 1 < line.length()
            && line.charAt(idx) == '/'
            && line.charAt(idx + 1) == '*') {
          inBlockComment = true;
          idx += 2;
        } else {
          code.append(line.charAt(idx));
          idx++;
        }
      }
      flags[i] = !code.toString().trim().isEmpty();
    }
    return flags;
  }

  private static int countCodeLines(boolean[] codeFlags, int startLine1Based, int endLine1Based) {
    int lo = Math.max(0, startLine1Based - 1);
    int hi = Math.min(codeFlags.length - 1, endLine1Based - 1);
    int count = 0;
    for (int i = lo; i <= hi; i++) {
      if (codeFlags[i]) {
        count++;
      }
    }
    return count;
  }

  private static int lineNumberAt(String source, int offset) {
    int line = 1;
    int limit = Math.min(offset, source.length());
    for (int i = 0; i < limit; i++) {
      if (source.charAt(i) == '\n') {
        line++;
      }
    }
    return line;
  }
}
