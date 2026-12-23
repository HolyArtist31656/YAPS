// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;

/** Verifies that yaps-core uses the Java code of WPILib only, never {@code wpimathjni}. */
final class CoreWithoutWpilibNativesTest {

  private static final Pattern WPILIB_JNI = Pattern.compile("\\borg\\.wpilib\\.\\S*JNI");

  /** Uses every part of the API that touches WPILib geometry, in a JVM of its own. */
  static final class HeadlessProgram {
    private HeadlessProgram() {}

    public static void main(final String[] args) {
      SimWorldConfig config =
          new SimWorldConfig(new RobotSimConfig())
              .withHeadless(true)
              .withRobotCount(2)
              .withGamePieceCount(2);
      try (SimWorld world = new SimWorld(config)) {
        world.setSimPose(new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(30.0)));
        world.setSimPose(new Pose3d(3.0, 3.0, 0.0, new Rotation3d(0.0, 0.0, 0.4)), true);
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0.5, 0.2));
        world
            .getGamePieces()
            .launch(new Translation3d(2.0, 2.0, 0.5), new Translation3d(1.0, 0.0, 1.0));
        for (int i = 0; i < 10; i++) {
          world.simIterate();
        }
        world
            .getRobot(0)
            .setModuleInputs(
                Units.Volts.of(3.0),
                Units.Volts.of(3.0),
                Units.Volts.of(3.0),
                Units.Volts.of(3.0),
                Rotation2d.ZERO,
                Rotation2d.ZERO,
                Rotation2d.ZERO,
                Rotation2d.ZERO);
        world.simIterate();
        world.getSimPose();
        for (FieldOrigin origin : FieldOrigin.values()) {
          world.getRobotPoses(origin);
          world.getGamePieces().getPoses(origin);
          world.getFieldPanelPoses(origin);
        }
      }
    }
  }

  @Test
  void aHeadlessWorldLoadsNoWpilibJniClass(@TempDir final Path folder) throws Exception {
    Path classLog = folder.resolve("classes.log");
    Path output = folder.resolve("output.log");
    Process java =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                // Relative, because -Xlog takes the colon of a Windows drive as a separator.
                "-Xlog:class+load:file=classes.log",
                "-cp",
                absoluteClassPath(),
                HeadlessProgram.class.getName())
            .directory(folder.toFile())
            .redirectErrorStream(true)
            .redirectOutput(output.toFile())
            .start();
    try {
      assertTrue(java.waitFor(60, TimeUnit.SECONDS), "the program did not finish");
    } finally {
      java.destroyForcibly();
    }
    assertEquals(0, java.exitValue(), () -> read(output));

    List<String> loaded = Files.readAllLines(classLog);
    assertTrue(loaded.stream().anyMatch(line -> line.contains("org.wpilib.math.geometry.Pose3d ")));
    assertEquals(
        List.of(), loaded.stream().filter(line -> WPILIB_JNI.matcher(line).find()).toList());
  }

  private static String absoluteClassPath() {
    String separator = System.getProperty("path.separator");
    return String.join(
        separator,
        Pattern.compile(separator, Pattern.LITERAL)
            .splitAsStream(System.getProperty("java.class.path"))
            .map(entry -> Path.of(entry).toAbsolutePath().toString())
            .toList());
  }

  private static String read(final Path file) {
    try {
      return Files.readString(file);
    } catch (IOException ex) {
      return ex.toString();
    }
  }
}
