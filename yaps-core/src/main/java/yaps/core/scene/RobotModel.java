// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Objects;
import org.jspecify.annotations.Nullable;

/**
 * A robot described by its own MJCF document, for use in place of the built-in box chassis.
 *
 * <p>The robot is the root body and everything attached to it. The root body needs a {@code
 * <freejoint/>}, and its frame is the WPILib robot frame: +X forward, +Y left, +Z up. A floor,
 * lights or solver options in the document are ignored, so a file that also opens in MuJoCo's
 * viewer works unchanged. {@code <include>} is not supported.
 *
 * <p>The simulation world adds four frictionless spheres for the wheels to stand on. Shapes of the
 * robot that reach the floor would drag, so give CAD wheels {@code contype="0" conaffinity="0"}.
 *
 * @param mjcfXml complete MJCF document
 * @param assetDirectory folder that relative mesh and texture paths start from, or {@code null} if
 *     the document has none
 * @param rootBodyName name of the robot's root body
 * @param originHeightMeters height of the root body's origin above the carpet when the wheels touch
 *     it; {@code 0} for models with their origin on the floor, as in AdvantageScope
 * @param componentBodyNames bodies to report as AdvantageScope components, in the order of the
 *     components in AdvantageScope's {@code config.json}; empty for every body below the root, in
 *     the order of the MJCF
 */
public record RobotModel(
    String mjcfXml,
    @Nullable Path assetDirectory,
    String rootBodyName,
    double originHeightMeters,
    List<String> componentBodyNames) {

  /** Validates all fields and copies the list of components. */
  public RobotModel {
    Objects.requireNonNull(mjcfXml, "mjcfXml");
    Objects.requireNonNull(rootBodyName, "rootBodyName");
    if (mjcfXml.isBlank()) {
      throw new IllegalArgumentException("mjcfXml must not be blank");
    }
    if (rootBodyName.isBlank()) {
      throw new IllegalArgumentException("rootBodyName must not be blank");
    }
    if (!Double.isFinite(originHeightMeters)) {
      throw new IllegalArgumentException("originHeightMeters must be finite");
    }
    componentBodyNames = List.copyOf(componentBodyNames);
  }

  /**
   * Reads a robot from an MJCF file. Relative mesh paths start from the file's folder.
   *
   * @param mjcfFile path of the MJCF file
   * @param rootBodyName name of the robot's root body
   * @return robot model with its origin on the floor
   * @throws UncheckedIOException if the file cannot be read
   */
  public static RobotModel fromMjcf(final Path mjcfFile, final String rootBodyName) {
    final Path file = mjcfFile.toAbsolutePath();
    try {
      return new RobotModel(Files.readString(file), file.getParent(), rootBodyName, 0.0, List.of());
    } catch (final IOException e) {
      throw new UncheckedIOException("Could not read robot MJCF " + file, e);
    }
  }

  /**
   * Wraps an MJCF document that is already in memory.
   *
   * @param mjcfXml complete MJCF document
   * @param assetDirectory folder that relative mesh and texture paths start from, or {@code null}
   * @param rootBodyName name of the robot's root body
   * @return robot model with its origin on the floor
   */
  public static RobotModel fromMjcfString(
      final String mjcfXml, final @Nullable Path assetDirectory, final String rootBodyName) {
    return new RobotModel(mjcfXml, assetDirectory, rootBodyName, 0.0, List.of());
  }

  /**
   * Returns a copy with a different origin height.
   *
   * @param heightMeters height of the root body's origin above the carpet in meters
   * @return changed copy
   */
  public RobotModel withOriginHeightMeters(final double heightMeters) {
    return new RobotModel(mjcfXml, assetDirectory, rootBodyName, heightMeters, componentBodyNames);
  }

  /**
   * Returns a copy that reports only the given bodies as AdvantageScope components.
   *
   * <p>Use this when the components of the AdvantageScope model are in another order than the
   * bodies of the MJCF, or when some bodies have no component of their own.
   *
   * @param bodyNames body names in the order of the AdvantageScope components, or none for every
   *     body below the root in the order of the MJCF
   * @return changed copy
   */
  public RobotModel withComponentBodies(final String... bodyNames) {
    return new RobotModel(
        mjcfXml, assetDirectory, rootBodyName, originHeightMeters, List.of(bodyNames));
  }
}
