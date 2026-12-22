// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Service-provider interface for FRC season field packages, discovered via {@link
 * java.util.ServiceLoader}.
 *
 * <p>{@code YapsWorld} currently uses only the field length, field width and carpet friction of the
 * {@link #manifest()}. It does not load the obstacles or {@link #mjcfFieldFragment()} yet.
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
   * collision geometry. {@code YapsWorld} does not load this fragment yet.
   *
   * @return MJCF geometry fragment string
   */
  String mjcfFieldFragment();
}
