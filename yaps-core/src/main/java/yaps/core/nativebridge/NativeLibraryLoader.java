// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.Optional;
import java.util.regex.Pattern;

/**
 * Resolves the platform-matched {@code yaps_native} shared library from JVM system properties,
 * environment variables, or WPILib's extracted JNI library search path.
 */
public final class NativeLibraryLoader {

  /** JVM system property overriding the native library path. */
  public static final String LIBRARY_PROPERTY = "yaps.native.library";

  /** Environment variable overriding the native library path. */
  public static final String LIBRARY_ENV = "YAPS_NATIVE_LIBRARY";

  private NativeLibraryLoader() {}

  /**
   * Returns the platform-specific shared library filename for {@code yaps_native}.
   *
   * @return {@code yaps_native.dll}, {@code libyaps_native.dylib}, or {@code libyaps_native.so}
   */
  public static String platformLibraryFileName() {
    String os = System.getProperty("os.name", "").toLowerCase(Locale.ROOT);
    if (os.contains("win")) {
      return "yaps_native.dll";
    }
    if (os.contains("mac") || os.contains("darwin")) {
      return "libyaps_native.dylib";
    }
    return "libyaps_native.so";
  }

  /**
   * Resolves the first existing {@code yaps_native} binary from system property, environment
   * variable, or {@code java.library.path}.
   *
   * @return resolved library path if present on disk
   */
  public static Optional<Path> resolveLibraryPath() {
    String prop = System.getProperty(LIBRARY_PROPERTY);
    if (prop != null && !prop.isBlank()) {
      Path candidate = Path.of(prop);
      if (Files.isRegularFile(candidate)) {
        return Optional.of(candidate);
      }
    }

    String env = System.getenv(LIBRARY_ENV);
    if (env != null && !env.isBlank()) {
      Path candidate = Path.of(env);
      if (Files.isRegularFile(candidate)) {
        return Optional.of(candidate);
      }
    }

    String fileName = platformLibraryFileName();
    String libPath = System.getProperty("java.library.path", "");
    for (String entry : libPath.split(Pattern.quote(File.pathSeparator), -1)) {
      if (entry.isBlank()) {
        continue;
      }
      Path candidate = Path.of(entry, fileName);
      if (Files.isRegularFile(candidate)) {
        return Optional.of(candidate);
      }
    }
    for (String relDir : new String[] {"build/jni/release", "build/jni/debug"}) {
      Path candidate = Path.of(relDir, fileName);
      if (Files.isRegularFile(candidate)) {
        return Optional.of(candidate.toAbsolutePath());
      }
    }
    return Optional.empty();
  }
}
