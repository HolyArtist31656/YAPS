// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Objects;

/**
 * Specification for a 2-stage cascading FRC elevator coupled via a MuJoCo equality constraint so
 * Stage 2 travels at twice Stage 1's vertical displacement with exact reflected inertia.
 *
 * @param name unique mechanism identifier
 * @param baseXMeters world X mount position in meters
 * @param baseYMeters world Y mount position in meters
 * @param baseZMeters world Z mount position in meters
 * @param firstStageMassKilograms mass of Stage 1 in kg
 * @param carriageMassKilograms mass of Stage 2 / carriage in kg
 * @param firstStageStrokeMeters vertical travel limit of Stage 1 in meters
 * @param reflectedArmatureKilograms reflected rotor inertia at Stage 1 linear axis in kg
 * @param dampingNewtonsPerMps linear viscous damping in N/(m/s)
 */
public record CascadingElevatorSpec(
    String name,
    double baseXMeters,
    double baseYMeters,
    double baseZMeters,
    double firstStageMassKilograms,
    double carriageMassKilograms,
    double firstStageStrokeMeters,
    double reflectedArmatureKilograms,
    double dampingNewtonsPerMps) {

  /** Validates elevator physical parameters fail-closed. */
  public CascadingElevatorSpec {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    if (!Double.isFinite(baseXMeters)
        || !Double.isFinite(baseYMeters)
        || !Double.isFinite(baseZMeters)) {
      throw new IllegalArgumentException("base coordinates must be finite");
    }
    if (!Double.isFinite(firstStageMassKilograms) || firstStageMassKilograms <= 0.0) {
      throw new IllegalArgumentException("firstStageMassKilograms must be finite and positive");
    }
    if (!Double.isFinite(carriageMassKilograms) || carriageMassKilograms <= 0.0) {
      throw new IllegalArgumentException("carriageMassKilograms must be finite and positive");
    }
    if (!Double.isFinite(firstStageStrokeMeters) || firstStageStrokeMeters <= 0.0) {
      throw new IllegalArgumentException("firstStageStrokeMeters must be finite and positive");
    }
    if (!Double.isFinite(reflectedArmatureKilograms) || reflectedArmatureKilograms < 0.0) {
      throw new IllegalArgumentException("reflectedArmatureKilograms must be finite non-negative");
    }
    if (!Double.isFinite(dampingNewtonsPerMps) || dampingNewtonsPerMps < 0.0) {
      throw new IllegalArgumentException("dampingNewtonsPerMps must be finite non-negative");
    }
  }
}
