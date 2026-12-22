// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

import java.util.List;
import java.util.Objects;

/**
 * Immutable metadata and analytic collision geometry describing an FRC season field package.
 *
 * <p>{@code YapsWorld} currently reads the field length, field width and carpet friction. The tag
 * count, asset digest and obstacles are carried along but do not change the simulation yet.
 *
 * @param seasonIdentifier permanent lowercase slug identifying the field package
 * @param displayName human-readable competition field name
 * @param fieldLengthMeters total field length along +X in meters
 * @param fieldWidthMeters total field width along +Y in meters
 * @param carpetFrictionCoefficient nominal tire-to-carpet friction coefficient
 * @param aprilTagCount number of official AprilTag fiducials on the field
 * @param collisionAssetDigest hex SHA-256 digest of the baked collision binary asset
 * @param obstacles immutable list of analytic static field obstacles
 */
public record SeasonFieldManifest(
    String seasonIdentifier,
    String displayName,
    double fieldLengthMeters,
    double fieldWidthMeters,
    double carpetFrictionCoefficient,
    int aprilTagCount,
    String collisionAssetDigest,
    List<FieldObstacle> obstacles) {

  /**
   * Analytic axis-aligned static obstacle box placed on the competition field.
   *
   * @param name descriptive obstacle identifier
   * @param centerXMeters box center X in Blue-origin NWU meters
   * @param centerYMeters box center Y in Blue-origin NWU meters
   * @param centerZMeters box center Z in Blue-origin NWU meters
   * @param halfExtentXMeters box half-size along X in meters
   * @param halfExtentYMeters box half-size along Y in meters
   * @param halfExtentZMeters box half-size along Z in meters
   */
  public record FieldObstacle(
      String name,
      double centerXMeters,
      double centerYMeters,
      double centerZMeters,
      double halfExtentXMeters,
      double halfExtentYMeters,
      double halfExtentZMeters) {

    /** Validates non-blank obstacle naming and positive finite extents. */
    public FieldObstacle {
      Objects.requireNonNull(name, "name must not be null");
      if (name.isBlank()) {
        throw new IllegalArgumentException("name must not be blank");
      }
      if (!Double.isFinite(centerXMeters)
          || !Double.isFinite(centerYMeters)
          || !Double.isFinite(centerZMeters)
          || !Double.isFinite(halfExtentXMeters)
          || !Double.isFinite(halfExtentYMeters)
          || !Double.isFinite(halfExtentZMeters)
          || halfExtentXMeters <= 0.0
          || halfExtentYMeters <= 0.0
          || halfExtentZMeters <= 0.0) {
        throw new IllegalArgumentException("Obstacle center and half-extents must be finite > 0");
      }
    }
  }

  /** Validates field dimensions, digest presence, and defensive obstacle list copy. */
  public SeasonFieldManifest {
    Objects.requireNonNull(seasonIdentifier, "seasonIdentifier must not be null");
    Objects.requireNonNull(displayName, "displayName must not be null");
    Objects.requireNonNull(collisionAssetDigest, "collisionAssetDigest must not be null");
    Objects.requireNonNull(obstacles, "obstacles must not be null");
    if (seasonIdentifier.isBlank() || displayName.isBlank() || collisionAssetDigest.isBlank()) {
      throw new IllegalArgumentException("Identifier, displayName, and digest must not be blank");
    }
    if (!Double.isFinite(fieldLengthMeters)
        || fieldLengthMeters <= 0.0
        || !Double.isFinite(fieldWidthMeters)
        || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("Field dimensions must be finite and > 0");
    }
    if (!Double.isFinite(carpetFrictionCoefficient) || carpetFrictionCoefficient <= 0.0) {
      throw new IllegalArgumentException("carpetFrictionCoefficient must be finite and > 0");
    }
    if (aprilTagCount < 0) {
      throw new IllegalArgumentException("aprilTagCount must be >= 0");
    }
    obstacles = List.copyOf(obstacles);
  }
}
