// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.io.IOException;
import java.lang.System.Logger;
import java.lang.System.Logger.Level;
import java.nio.file.Path;
import java.util.List;
import yaps.core.nativebridge.NativeLibraryLoader;

/**
 * The showcase scenes of YAPS. They run in MuJoCo without a window, and each run gives the same
 * frames on the same machine.
 *
 * <p>Run them with {@code ./gradlew runTeaserScenarios -Dyaps.native.library=<path>}.
 */
public final class TeaserScenarios {

  private static final Logger LOGGER = System.getLogger(TeaserScenarios.class.getName());

  private static final List<TeaserScenario> SCENARIOS =
      List.of(
          new ClimbingScenario(),
          new BallPhysicsScenario(),
          new RobotImpactScenario(),
          new FullRobotIntakeScenario());

  private TeaserScenarios() {}

  /**
   * Returns the names of the scenes, which are also the names of their folders.
   *
   * @return scene names in the order they run
   */
  public static List<String> sceneIds() {
    return SCENARIOS.stream().map(TeaserScenario::sceneId).toList();
  }

  /**
   * Simulates one scene and writes it with {@link TeaserCaptureWriter}.
   *
   * @param sceneId one of {@link #sceneIds()}
   * @param nativeLibrary YAPS native library that was built with MuJoCo
   * @param outputDirectory folder that gets a folder for the scene
   * @return folder of the scene
   * @throws IOException if a file cannot be written
   * @throws IllegalStateException if MuJoCo is missing or the scene did not play out as scripted
   */
  public static Path capture(
      final String sceneId, final Path nativeLibrary, final Path outputDirectory)
      throws IOException {
    TeaserScenario scenario =
        SCENARIOS.stream()
            .filter(candidate -> candidate.sceneId().equals(sceneId))
            .findFirst()
            .orElseThrow(() -> new IllegalArgumentException("There is no scene " + sceneId));
    String mjcf = scenario.mjcf();
    Path directory = outputDirectory.resolve(sceneId);
    try (TeaserSimulation simulation =
        new TeaserSimulation(nativeLibrary, mjcf, scenario.sampleHz())) {
      List<TeaserFrame> frames = scenario.simulate(simulation);
      try (TeaserCaptureWriter writer =
          new TeaserCaptureWriter(
              directory,
              mjcf,
              simulation.layout().nq(),
              simulation.layout().nv(),
              scenario.sampleHz())) {
        for (TeaserFrame frame : frames) {
          writer.writeFrame(frame.timestampSeconds(), frame.qpos(), frame.event(), frame.metrics());
        }
      }
    }
    return directory;
  }

  /**
   * Captures all scenes.
   *
   * @param args the output folder
   * @throws IOException if a file cannot be written
   */
  public static void main(final String[] args) throws IOException {
    if (args.length != 1) {
      throw new IllegalArgumentException("Expected one argument, the output folder");
    }
    Path nativeLibrary =
        NativeLibraryLoader.resolveLibraryPath()
            .orElseThrow(
                () ->
                    new IllegalStateException(
                        "The scenes need MuJoCo. Set -D"
                            + NativeLibraryLoader.LIBRARY_PROPERTY
                            + "=<path> or the environment variable "
                            + NativeLibraryLoader.LIBRARY_ENV
                            + " to "
                            + NativeLibraryLoader.platformLibraryFileName()));
    for (String sceneId : sceneIds()) {
      Path directory = capture(sceneId, nativeLibrary, Path.of(args[0]));
      LOGGER.log(Level.INFO, "Captured " + directory);
    }
  }
}
