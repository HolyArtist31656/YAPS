// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.nio.file.Path;
import java.util.Optional;
import yaps.core.nativebridge.NativeLibraryLoader;

/**
 * Finds the {@code yaps_native} shared library.
 *
 * @deprecated {@link yaps.core.runtime.SimWorld} finds the library itself. To look it up yourself,
 *     use {@link NativeLibraryLoader}.
 */
@Deprecated
public final class YapsNativeLoader {

  /** JVM system property overriding the native library path. */
  public static final String LIBRARY_PROPERTY = NativeLibraryLoader.LIBRARY_PROPERTY;

  /** Environment variable overriding the native library path. */
  public static final String LIBRARY_ENV = NativeLibraryLoader.LIBRARY_ENV;

  private YapsNativeLoader() {}

  /**
   * Returns the platform-specific shared library filename for {@code yaps_native}.
   *
   * @return {@code yaps_native.dll}, {@code libyaps_native.dylib}, or {@code libyaps_native.so}
   */
  public static String platformLibraryFileName() {
    return NativeLibraryLoader.platformLibraryFileName();
  }

  /**
   * Resolves the first existing {@code yaps_native} binary from system property, environment
   * variable, or {@code java.library.path}.
   *
   * @return resolved library path if present on disk
   */
  public static Optional<Path> resolveLibraryPath() {
    return NativeLibraryLoader.resolveLibraryPath();
  }
}
