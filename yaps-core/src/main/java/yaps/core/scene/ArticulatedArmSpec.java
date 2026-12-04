// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Objects;

/**
 * Specification for a single-jointed articulated FRC arm rotating about the Y-axis in the XZ plane
 * with reflected gearbox rotor armature.
 *
 * @param name unique mechanism identifier
 * @param pivotXMeters world X pivot position in meters
 * @param pivotYMeters world Y pivot position in meters
 * @param pivotZMeters world Z pivot position in meters
 * @param massKilograms arm rigid-body mass in kg
 * @param lengthMeters arm length from pivot to tip in meters
 * @param reflectedArmatureKgMetersSq reflected rotor inertia (J_r * G^2) in kg*m^2
 * @param dampingNmPerRadPerSec rotational viscous damping in N*m/(rad/s)
 */
public record ArticulatedArmSpec(
    String name,
    double pivotXMeters,
    double pivotYMeters,
    double pivotZMeters,
    double massKilograms,
    double lengthMeters,
    double reflectedArmatureKgMetersSq,
    double dampingNmPerRadPerSec) {

  /** Validates arm physical parameters fail-closed. */
  public ArticulatedArmSpec {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    if (!Double.isFinite(pivotXMeters)
        || !Double.isFinite(pivotYMeters)
        || !Double.isFinite(pivotZMeters)) {
      throw new IllegalArgumentException("pivot coordinates must be finite");
    }
    if (!Double.isFinite(massKilograms) || massKilograms <= 0.0) {
      throw new IllegalArgumentException("massKilograms must be finite and positive");
    }
    if (!Double.isFinite(lengthMeters) || lengthMeters <= 0.0) {
      throw new IllegalArgumentException("lengthMeters must be finite and positive");
    }
    if (!Double.isFinite(reflectedArmatureKgMetersSq) || reflectedArmatureKgMetersSq < 0.0) {
      throw new IllegalArgumentException("reflectedArmatureKgMetersSq must be finite non-negative");
    }
    if (!Double.isFinite(dampingNmPerRadPerSec) || dampingNmPerRadPerSec < 0.0) {
      throw new IllegalArgumentException("dampingNmPerRadPerSec must be finite non-negative");
    }
  }
}
