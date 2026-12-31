// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.foreign.Linker;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;

/**
 * End-to-end Java 25 FFM integration tests exercising {@link NativePhysicsBridge} against the
 * compiled {@code yaps_native} shared library.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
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
  void aLibraryOfAnotherVersionIsRefused() throws Throwable {
    assertEquals(
        0, NativePhysicsBridge.readAbiVersion(name -> Optional.empty(), Linker.nativeLinker()));
    final Path library = Path.of("libyaps_native.so");
    for (final int other : new int[] {0, 1, NativePhysicsBridge.ABI_VERSION + 1}) {
      final String message =
          String.valueOf(
              assertThrows(
                      IllegalStateException.class,
                      () -> NativePhysicsBridge.requireAbiVersion(library, other))
                  .getMessage());
      assertTrue(message.contains("another version of YAPS"), message);
    }
    NativePhysicsBridge.requireAbiVersion(library, NativePhysicsBridge.ABI_VERSION);
  }

  @Test
  void theRobotPlacementIsAsLongAsInTheHeader() {
    assertEquals(96L, NativePhysicsBridge.ROBOT_PLACEMENT_LAYOUT.byteSize());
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
  void setpointReachesMjcfActuatorUnchangedForEveryControlMode() {
    final Path libraryPath = NativeLibraryTestSupport.requireMujoco();
    final String mjcf =
        """
        <mujoco model="position_servo">
          <worldbody>
            <body name="slider">
              <joint name="slide" type="slide" axis="1 0 0" damping="20"/>
              <geom type="sphere" size="0.1" mass="1.0"/>
            </body>
          </worldbody>
          <actuator>
            <position joint="slide" kp="100"/>
          </actuator>
        </mujoco>
        """;
    final SimulationWorldConfig config = SimulationWorldConfig.builder().build();

    for (final int controlMode : new int[] {0, 1, 2, 3, 99}) {
      try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
        bridge.loadMjcf(mjcf);
        bridge.queueActuatorCommand(0, controlMode, 0.35, 12.0);
        bridge.step(3.0);
        assertEquals(
            0.35, bridge.readBodySnapshot(0).positionXMeters(), 1e-6, "mode " + controlMode);
      }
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

  @Test
  void rejectsStepsLongerThanTenSecondsWithoutAdvancing() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config = SimulationWorldConfig.builder().build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      // A timestamp, 20 ms in microseconds, and a value whose substep count overflows.
      for (final double tooLong : new double[] {10.001, 3600.0, 20_000.0, 1e16, 1e300}) {
        assertThrows(IllegalArgumentException.class, () -> bridge.step(tooLong));
      }
      assertEquals(0L, bridge.totalSubstepsExecuted());
      bridge.step(10.0);
      assertEquals(10.0, bridge.simulatedTimeSeconds(), 1e-9);
    }
  }
}
