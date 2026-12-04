// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Objects;

/**
 * Analytic FRC playing field floor and perimeter guardrail specification in the WPILib Center/Red
 * NWU coordinate frame.
 *
 * @param lengthMeters playable carpet length along X in meters
 * @param widthMeters playable carpet width along Y in meters
 * @param wallHeightMeters perimeter guardrail height along Z in meters
 * @param floorMaterial carpet contact material
 * @param wallMaterial perimeter guardrail contact material
 */
public record FieldBoundarySpec(
    double lengthMeters,
    double widthMeters,
    double wallHeightMeters,
    SurfaceMaterial floorMaterial,
    SurfaceMaterial wallMaterial) {

  /** Standard FRC nominal field boundary (16.54 m x 8.21 m, 0.51 m perimeter walls). */
  public static final FieldBoundarySpec STANDARD_FRC =
      new FieldBoundarySpec(
          16.54, 8.21, 0.51, SurfaceMaterial.FRC_CARPET, SurfaceMaterial.POLYCARBONATE);

  /** Validates dimensions and materials fail-closed. */
  public FieldBoundarySpec {
    if (!Double.isFinite(lengthMeters) || lengthMeters <= 0.0) {
      throw new IllegalArgumentException("lengthMeters must be finite and positive");
    }
    if (!Double.isFinite(widthMeters) || widthMeters <= 0.0) {
      throw new IllegalArgumentException("widthMeters must be finite and positive");
    }
    if (!Double.isFinite(wallHeightMeters) || wallHeightMeters <= 0.0) {
      throw new IllegalArgumentException("wallHeightMeters must be finite and positive");
    }
    Objects.requireNonNull(floorMaterial, "floorMaterial");
    Objects.requireNonNull(wallMaterial, "wallMaterial");
  }
}
