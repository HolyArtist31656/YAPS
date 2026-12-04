// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

/**
 * All-Reynolds sphere drag correlation from Morrison (2013), capturing laminar Stokes flow,
 * subcritical Newton plateau, and the high-Reynolds drag crisis transition.
 */
public final class MorrisonDragModel {

  private static final double MINIMUM_REYNOLDS = 1.0e-3;

  private MorrisonDragModel() {}

  /**
   * Computes the dimensionless Reynolds number for a sphere moving through a fluid.
   *
   * @param speedMetersPerSecond relative airspeed magnitude in meters per second
   * @param diameterMeters sphere diameter in meters
   * @param airDensityKgPerCubicMeter fluid density in kg/m^3
   * @param dynamicViscosityPascalSeconds fluid dynamic viscosity in Pa*s
   * @return dimensionless Reynolds number
   */
  public static double reynoldsNumber(
      final double speedMetersPerSecond,
      final double diameterMeters,
      final double airDensityKgPerCubicMeter,
      final double dynamicViscosityPascalSeconds) {
    if (!Double.isFinite(speedMetersPerSecond) || speedMetersPerSecond < 0.0) {
      throw new IllegalArgumentException("speedMetersPerSecond must be finite and >= 0");
    }
    if (!Double.isFinite(diameterMeters) || diameterMeters <= 0.0) {
      throw new IllegalArgumentException("diameterMeters must be finite and > 0");
    }
    if (!Double.isFinite(airDensityKgPerCubicMeter) || airDensityKgPerCubicMeter <= 0.0) {
      throw new IllegalArgumentException("airDensityKgPerCubicMeter must be finite and > 0");
    }
    if (!Double.isFinite(dynamicViscosityPascalSeconds) || dynamicViscosityPascalSeconds <= 0.0) {
      throw new IllegalArgumentException("dynamicViscosityPascalSeconds must be finite and > 0");
    }
    return (airDensityKgPerCubicMeter * speedMetersPerSecond * diameterMeters)
        / dynamicViscosityPascalSeconds;
  }

  /**
   * Evaluates Morrison's (2013) sphere drag coefficient {@code Cd(Re)}.
   *
   * @param reynoldsNumber dimensionless Reynolds number (clamped below at {@code 1e-3})
   * @return sphere drag coefficient
   */
  public static double sphereDragCoefficient(final double reynoldsNumber) {
    if (!Double.isFinite(reynoldsNumber) || reynoldsNumber < 0.0) {
      throw new IllegalArgumentException("reynoldsNumber must be finite and >= 0");
    }
    double re = Math.max(MINIMUM_REYNOLDS, reynoldsNumber);
    double stokes = 24.0 / re;
    double transitionRatio = re / 5.0;
    double intermediate = (2.6 * transitionRatio) / (1.0 + Math.pow(transitionRatio, 1.52));
    double crisisRatio = re / 2.63e5;
    double crisisTerm =
        (0.411 * Math.pow(crisisRatio, -7.94)) / (1.0 + Math.pow(crisisRatio, -8.00));
    double highReRatio = re / 1.0e6;
    double supercritical = (0.25 * highReRatio) / (1.0 + highReRatio);
    return stokes + intermediate + crisisTerm + supercritical;
  }
}
