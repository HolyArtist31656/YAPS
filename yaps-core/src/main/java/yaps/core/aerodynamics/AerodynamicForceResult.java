// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

import java.util.Objects;

/**
 * Full 3D aerodynamic force, spin-decay torque, and dimensionless flow diagnostic snapshot.
 *
 * @param dragForceNewtons 3D aerodynamic drag force opposing airspeed
 * @param magnusForceNewtons 3D Magnus lift force directed along {@code omega x v}
 * @param buoyancyForceZNewtons upward buoyancy force along +Z
 * @param netForceNewtons combined drag, Magnus, and buoyancy force (excluding gravity)
 * @param spinDecayTorqueNewtonMeters 3D aerodynamic torque opposing angular velocity
 * @param reynoldsNumber instantaneous Reynolds number
 * @param dragCoefficient effective drag coefficient
 * @param liftCoefficient saturating Magnus lift coefficient
 * @param spinParameter dimensionless spin ratio {@code (|omega| * r) / |v|}
 */
public record AerodynamicForceResult(
    AerodynamicVector3 dragForceNewtons,
    AerodynamicVector3 magnusForceNewtons,
    double buoyancyForceZNewtons,
    AerodynamicVector3 netForceNewtons,
    AerodynamicVector3 spinDecayTorqueNewtonMeters,
    double reynoldsNumber,
    double dragCoefficient,
    double liftCoefficient,
    double spinParameter) {

  /** Validates that vector fields are non-null and scalar diagnostics are finite. */
  public AerodynamicForceResult {
    Objects.requireNonNull(dragForceNewtons, "dragForceNewtons must not be null");
    Objects.requireNonNull(magnusForceNewtons, "magnusForceNewtons must not be null");
    Objects.requireNonNull(netForceNewtons, "netForceNewtons must not be null");
    Objects.requireNonNull(
        spinDecayTorqueNewtonMeters, "spinDecayTorqueNewtonMeters must not be null");
    if (!Double.isFinite(buoyancyForceZNewtons)
        || !Double.isFinite(reynoldsNumber)
        || !Double.isFinite(dragCoefficient)
        || !Double.isFinite(liftCoefficient)
        || !Double.isFinite(spinParameter)) {
      throw new IllegalArgumentException("Aerodynamic diagnostics must be finite");
    }
  }
}
