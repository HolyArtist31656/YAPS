// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Assumptions;
import yaps.core.config.SimulationWorldConfig;

/** Locates the {@code yaps_native} shared library for tests. */
@SuppressWarnings("deprecation") // Also covers the older names.
public final class NativeLibraryTestSupport {

  private static final Path BUILD_DIR = Path.of("../yaps-native/build");

  private NativeLibraryTestSupport() {}

  /**
   * Returns the library named by {@code yaps.native.library}, or the platform's default CMake
   * output when the property is not set. The returned file may not exist.
   */
  public static Path resolve() {
    String configured = System.getProperty("yaps.native.library", "");
    if (!configured.isBlank()) {
      return Path.of(configured);
    }
    return BUILD_DIR.resolve(System.mapLibraryName("yaps_native"));
  }

  /**
   * Returns the library path, or reports the calling test as skipped when the library is missing or
   * was built without MuJoCo.
   */
  public static Path requireMujoco() {
    Path library = resolve();
    Assumptions.assumeTrue(
        Files.isRegularFile(library), () -> "yaps_native not found, skipping: " + library);
    SimulationWorldConfig config = SimulationWorldConfig.builder().build();
    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(library, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled in native lib");
    }
    return library;
  }
}
