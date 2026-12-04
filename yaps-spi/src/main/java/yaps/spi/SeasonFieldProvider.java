// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Service-provider interface discovered via {@link java.util.ServiceLoader} to load modular FRC
 * season field packages without modifying {@code yaps-core}.
 */
public interface SeasonFieldProvider {

  /**
   * Returns the unique lowercase identifier for this season field package.
   *
   * @return permanent season field identifier
   */
  String seasonIdentifier();

  /**
   * Returns the validated manifest describing field dimensions, tags, and static obstacles.
   *
   * @return immutable season field manifest
   */
  SeasonFieldManifest manifest();

  /**
   * Returns a valid MuJoCo MJCF {@code <geom>} XML fragment representing this field's static
   * collision geometry.
   *
   * @return MJCF geometry fragment string
   */
  String mjcfFieldFragment();
}
