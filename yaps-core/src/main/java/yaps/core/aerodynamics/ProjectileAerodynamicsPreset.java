// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

import java.util.Objects;

/**
 * Physical and aerodynamic properties of a spinning spherical FRC projectile.
 *
 * @param name descriptive preset identifier
 * @param massKilograms projectile dry mass in kilograms
 * @param diameterMeters projectile outer diameter in meters
 * @param momentOfInertiaKgMetersSquared rotational moment of inertia in kg*m^2
 * @param dragScale dimensionless multiplier adjusting smooth-sphere drag for surface texture
 * @param maxLiftCoefficient asymptotic Magnus lift saturation coefficient
 * @param liftSaturationSlope exponential rise rate of Magnus lift with spin parameter
 * @param spinDecayCoefficient dimensionless rotational aerodynamic drag coefficient
 * @param airDensityKgPerCubicMeter ambient air density in kg/m^3
 * @param dynamicViscosityPascalSeconds ambient air dynamic viscosity in Pa*s
 */
public record ProjectileAerodynamicsPreset(
    String name,
    double massKilograms,
    double diameterMeters,
    double momentOfInertiaKgMetersSquared,
    double dragScale,
    double maxLiftCoefficient,
    double liftSaturationSlope,
    double spinDecayCoefficient,
    double airDensityKgPerCubicMeter,
    double dynamicViscosityPascalSeconds) {

  /** Standard sea-level air density in kg/m^3. */
  public static final double STANDARD_AIR_DENSITY_KG_PER_M3 = 1.225;

  /** Standard sea-level dynamic air viscosity in Pa*s. */
  public static final double STANDARD_AIR_VISCOSITY_PA_S = 1.81e-5;

  /** Standard 24 cm FRC foam/urethane cargo sphere preset. */
  public static final ProjectileAerodynamicsPreset FOAM_SPHERE =
      new ProjectileAerodynamicsPreset(
          "foam_sphere",
          0.27,
          0.24,
          0.0026,
          1.0,
          0.45,
          2.2,
          0.035,
          STANDARD_AIR_DENSITY_KG_PER_M3,
          STANDARD_AIR_VISCOSITY_PA_S);

  /**
   * 2026 REBUILT {@code FUEL} ball: a high-density foam sphere of 0.2155 kg and 0.150 m.
   *
   * <p>The mass is the production average in the <a
   * href="https://community.firstinspires.org/hubfs/blog/frc/2026-scoring-element-whitepaper-am.pdf">AndyMark
   * and FIRST scoring element report</a> (rev. Aug. 2026, Table 4: 216 g over 210 balls, after a
   * change from 200 g to 215 g). The diameter is the 5.91 in game value, also used by FuelSim and
   * maple-sim. The moment of inertia is that of a uniform solid sphere, {@code 0.4 m r^2}.
   *
   * <p>The drag scale raises the smooth-sphere curve to {@code Cd = 0.47} at 10 m/s, the value used
   * by FuelSim. The lift and spin decay coefficients are the generic foam ball values of {@link
   * #FOAM_SPHERE}. They have not been measured for FUEL.
   */
  public static final ProjectileAerodynamicsPreset FUEL_SPHERE =
      new ProjectileAerodynamicsPreset(
          "fuel_sphere",
          0.2155,
          0.150,
          4.84875e-4,
          1.10,
          0.45,
          2.2,
          0.035,
          STANDARD_AIR_DENSITY_KG_PER_M3,
          STANDARD_AIR_VISCOSITY_PA_S);

  /** Lightweight hollow sphere where buoyancy and added mass noticeably alter flight. */
  public static final ProjectileAerodynamicsPreset LIGHTWEIGHT_HOLLOW_SPHERE =
      new ProjectileAerodynamicsPreset(
          "lightweight_hollow_sphere",
          0.14,
          0.24,
          0.0018,
          1.05,
          0.48,
          2.4,
          0.04,
          STANDARD_AIR_DENSITY_KG_PER_M3,
          STANDARD_AIR_VISCOSITY_PA_S);

  /** Validates physical positivity and finiteness bounds. */
  public ProjectileAerodynamicsPreset {
    Objects.requireNonNull(name, "name must not be null");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositiveFinite(massKilograms, "massKilograms");
    requirePositiveFinite(diameterMeters, "diameterMeters");
    requirePositiveFinite(momentOfInertiaKgMetersSquared, "momentOfInertiaKgMetersSquared");
    requirePositiveFinite(dragScale, "dragScale");
    requireNonNegativeFinite(maxLiftCoefficient, "maxLiftCoefficient");
    requirePositiveFinite(liftSaturationSlope, "liftSaturationSlope");
    requireNonNegativeFinite(spinDecayCoefficient, "spinDecayCoefficient");
    requirePositiveFinite(airDensityKgPerCubicMeter, "airDensityKgPerCubicMeter");
    requirePositiveFinite(dynamicViscosityPascalSeconds, "dynamicViscosityPascalSeconds");
  }

  /**
   * Returns the projectile radius in meters.
   *
   * @return radius in meters
   */
  public double radiusMeters() {
    return 0.5 * diameterMeters;
  }

  /**
   * Returns the frontal cross-sectional area in square meters.
   *
   * @return cross-sectional area in m^2
   */
  public double crossSectionalAreaSquareMeters() {
    double r = radiusMeters();
    return Math.PI * r * r;
  }

  /**
   * Returns the displaced spherical air volume in cubic meters.
   *
   * @return displaced volume in m^3
   */
  public double displacedVolumeCubicMeters() {
    double r = radiusMeters();
    return (4.0 / 3.0) * Math.PI * r * r * r;
  }

  /**
   * Returns the spherical potential-flow added mass {@code 0.5 * rho * V} in kilograms.
   *
   * @return added mass in kilograms
   */
  public double addedMassKilograms() {
    return 0.5 * airDensityKgPerCubicMeter * displacedVolumeCubicMeters();
  }

  /**
   * Returns the effective translational inertia {@code m + m_added} in kilograms.
   *
   * @return effective translational mass in kilograms
   */
  public double effectiveTranslationalMassKilograms() {
    return massKilograms + addedMassKilograms();
  }

  /**
   * Returns the upward aerodynamic buoyancy force in newtons.
   *
   * @param gravityMetersPerSecondSquared local gravitational acceleration magnitude in m/s^2
   * @return upward buoyancy force in newtons
   */
  public double buoyancyForceNewtons(final double gravityMetersPerSecondSquared) {
    requireNonNegativeFinite(gravityMetersPerSecondSquared, "gravityMetersPerSecondSquared");
    return airDensityKgPerCubicMeter * displacedVolumeCubicMeters() * gravityMetersPerSecondSquared;
  }

  private static void requirePositiveFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and > 0");
    }
  }

  private static void requireNonNegativeFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and >= 0");
    }
  }
}
