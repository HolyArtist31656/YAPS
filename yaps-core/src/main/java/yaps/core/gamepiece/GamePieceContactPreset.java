// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import java.util.Objects;

/**
 * Viscoelastic Hunt-Crossley and Coulomb friction parameters for an FRC game piece.
 *
 * @param name descriptive preset identifier
 * @param stiffnessNewtonsPerMeterPowN nonlinear contact stiffness coefficient
 * @param hertzExponent Hertzian indentation exponent (typically 1.5 for spheres)
 * @param restitutionCoefficient nominal coefficient of restitution in [0, 1]
 * @param nominalImpactSpeedMetersPerSecond reference impact speed used to calibrate damping
 * @param staticFrictionCoefficient Coulomb static friction coefficient
 * @param kineticFrictionCoefficient Coulomb kinetic friction coefficient
 */
public record GamePieceContactPreset(
    String name,
    double stiffnessNewtonsPerMeterPowN,
    double hertzExponent,
    double restitutionCoefficient,
    double nominalImpactSpeedMetersPerSecond,
    double staticFrictionCoefficient,
    double kineticFrictionCoefficient) {

  /** Compliant EVA foam ring preset. */
  public static final GamePieceContactPreset FOAM_RING =
      new GamePieceContactPreset("foam_ring", 18_000.0, 1.5, 0.42, 3.0, 0.72, 0.58);

  /** Compliant polyurethane sphere preset. */
  public static final GamePieceContactPreset URETHANE_SPHERE =
      new GamePieceContactPreset("urethane_sphere", 35_000.0, 1.5, 0.58, 4.0, 0.80, 0.65);

  /** Rigid polymer tube preset. */
  public static final GamePieceContactPreset RIGID_POLYMER_TUBE =
      new GamePieceContactPreset("rigid_polymer_tube", 250_000.0, 1.5, 0.35, 2.5, 0.40, 0.32);

  /** Validates physical bounds for all contact preset parameters. */
  public GamePieceContactPreset {
    Objects.requireNonNull(name, "name must not be null");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositiveFinite(stiffnessNewtonsPerMeterPowN, "stiffnessNewtonsPerMeterPowN");
    if (!Double.isFinite(hertzExponent) || hertzExponent < 1.0) {
      throw new IllegalArgumentException("hertzExponent must be finite and >= 1.0");
    }
    if (!Double.isFinite(restitutionCoefficient)
        || restitutionCoefficient < 0.0
        || restitutionCoefficient > 1.0) {
      throw new IllegalArgumentException("restitutionCoefficient must be within [0.0, 1.0]");
    }
    requirePositiveFinite(nominalImpactSpeedMetersPerSecond, "nominalImpactSpeedMetersPerSecond");
    requireNonNegativeFinite(staticFrictionCoefficient, "staticFrictionCoefficient");
    requireNonNegativeFinite(kineticFrictionCoefficient, "kineticFrictionCoefficient");
    if (kineticFrictionCoefficient > staticFrictionCoefficient) {
      throw new IllegalArgumentException(
          "kineticFrictionCoefficient must not exceed staticFrictionCoefficient");
    }
  }

  /**
   * Computes the Hunt-Crossley hysteresis damping factor calibrated to the nominal impact speed.
   *
   * @return hysteresis damping factor in seconds per meter
   */
  public double dampingFactorSecondsPerMeter() {
    return 1.5 * (1.0 - restitutionCoefficient) / nominalImpactSpeedMetersPerSecond;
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
