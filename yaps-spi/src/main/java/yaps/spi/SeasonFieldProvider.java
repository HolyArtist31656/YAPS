// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Service Provider Interface discovered via {@link java.util.ServiceLoader} to load data-driven FRC
 * Season Field Packages without coupling {@code yaps-core} to any specific season.
 */
public interface SeasonFieldProvider {

  /**
   * Returns the human-readable game name provided by this field pack (for example, {@code
   * "Rebuilt"}).
   *
   * @return non-empty game name
   */
  String gameName();

  /**
   * Returns the classpath resource path to the declarative {@code field-manifest.json} describing
   * field collision bundles, materials, AprilTag layouts, and trigger volumes.
   *
   * @return classpath path to the field manifest JSON
   */
  String manifestResourcePath();
}
