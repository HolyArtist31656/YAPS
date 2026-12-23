// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Service-provider interface for FRC season field packages, discovered via {@link
 * java.util.ServiceLoader}.
 *
 * <p>A world with MuJoCo loads the {@link #manifest()} and the {@link #mjcfFieldFragment()} once,
 * when it is created. Put plain boxes in the manifest and all other shapes in the fragment.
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
   * Returns extra field geometry as MJCF, or an empty string if the manifest describes everything.
   *
   * <p>The world copies the text into its {@code <worldbody>}, so return elements such as {@code
   * <geom>} and {@code <body>} without a wrapper around them. Positions are in Blue-origin meters
   * and angles in degrees. Do not repeat the obstacles of the manifest, because the world would
   * then contain them twice.
   *
   * <p>A geom without contact attributes collides with robots and game pieces. A {@code <body>}
   * with a joint can move, for example a door or a loose game piece. {@code
   * SimWorld.getFieldParts()} returns where it is.
   *
   * @return MJCF elements for the world body, or an empty string
   */
  String mjcfFieldFragment();

  /**
   * Returns whether the world puts a solid wall along each side of the field.
   *
   * <p>Return {@code false} if the pack brings walls of its own, for example with an opening in
   * them. Bending walls replace the solid ones in any case.
   *
   * @return {@code true} by default
   */
  default boolean hasSolidWalls() {
    return true;
  }
}
