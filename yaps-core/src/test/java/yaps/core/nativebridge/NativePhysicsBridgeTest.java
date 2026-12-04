// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;

/**
 * End-to-end Java 25 FFM integration tests exercising {@link NativePhysicsBridge} against the
 * compiled {@code yaps_native} shared library.
 */
public final class NativePhysicsBridgeTest {

  private static Path requireNativeLibraryPath() {
    final String configuredPath = System.getProperty("yaps.native.library", "");
    Assumptions.assumeFalse(
        configuredPath.isBlank(), "yaps.native.library property not set; skipping native FFM test");
    final Path path = Path.of(configuredPath);
    Assumptions.assumeTrue(
        Files.isRegularFile(path), "Configured native library does not exist: " + path);
    return path;
  }

  @Test
  void advancesFixedOneKilohertzSubstepsAcrossFfmBoundary() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder()
            .withSubstepSeconds(0.001)
            .withDeterministicSeed(42L)
            .build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      assertEquals("mujoco", bridge.backendName());
      bridge.queueActuatorCommand(0, 0, 6.0, 12.4);
      bridge.step(0.02);

      assertEquals(20L, bridge.totalSubstepsExecuted());
      assertEquals(0.02, bridge.simulatedTimeSeconds(), 1e-12);
    }
  }

  @Test
  void rejectsNonFiniteActuatorCommandFailClosedInNativeKernel() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config = SimulationWorldConfig.builder().build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      bridge.queueActuatorCommand(0, 0, Double.NaN, 12.0);
      assertThrows(IllegalArgumentException.class, () -> bridge.step(0.02));
      assertEquals(0L, bridge.totalSubstepsExecuted());
    }
  }

  @Test
  void closeIsIdempotentAndBlocksSubsequentSteps() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config = SimulationWorldConfig.builder().build();

    final NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config);
    bridge.close();
    bridge.close();
    assertThrows(IllegalStateException.class, () -> bridge.step(0.02));
  }
}
