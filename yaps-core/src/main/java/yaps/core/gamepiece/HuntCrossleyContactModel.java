// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import java.util.Objects;

/**
 * Nonlinear viscoelastic Hunt-Crossley contact model with zero tensile adhesion and regularized
 * Coulomb friction.
 */
public final class HuntCrossleyContactModel {

  private static final double SLIP_REGULARIZATION_SPEED_MPS = 0.02;

  private final GamePieceContactPreset preset;

  /**
   * Contact force decomposition produced by a single Hunt-Crossley evaluation.
   *
   * @param normalForceNewtons unilateral compressive normal force (always &gt;= 0)
   * @param tangentialFrictionNewtons regularized tangential friction force opposing slip
   * @param elasticForceNewtons Hertzian elastic restoring component
   * @param dampingForceNewtons Hunt-Crossley hysteresis damping component
   */
  public record ContactForce(
      double normalForceNewtons,
      double tangentialFrictionNewtons,
      double elasticForceNewtons,
      double dampingForceNewtons) {}

  /**
   * Creates a Hunt-Crossley contact model for the specified game-piece preset.
   *
   * @param preset validated viscoelastic and friction preset
   */
  public HuntCrossleyContactModel(final GamePieceContactPreset preset) {
    this.preset = Objects.requireNonNull(preset, "preset must not be null");
  }

  /**
   * Returns the contact preset backing this model.
   *
   * @return game-piece contact preset
   */
  public GamePieceContactPreset preset() {
    return preset;
  }

  /**
   * Evaluates unilateral normal contact force and regularized tangential friction force.
   *
   * @param penetrationMeters indentation depth in meters (positive when overlapping)
   * @param approachRateMetersPerSecond rate of indentation change in meters per second
   * @param tangentialSlipSpeedMetersPerSecond relative tangential slip speed in meters per second
   * @return decomposed normal and tangential contact forces
   */
  public ContactForce computeContactForce(
      final double penetrationMeters,
      final double approachRateMetersPerSecond,
      final double tangentialSlipSpeedMetersPerSecond) {
    requireFinite(penetrationMeters, "penetrationMeters");
    requireFinite(approachRateMetersPerSecond, "approachRateMetersPerSecond");
    requireFinite(tangentialSlipSpeedMetersPerSecond, "tangentialSlipSpeedMetersPerSecond");

    if (penetrationMeters <= 0.0) {
      return new ContactForce(0.0, 0.0, 0.0, 0.0);
    }

    double elasticForce =
        preset.stiffnessNewtonsPerMeterPowN() * Math.pow(penetrationMeters, preset.hertzExponent());
    double dampingForce =
        elasticForce * preset.dampingFactorSecondsPerMeter() * approachRateMetersPerSecond;
    double normalForce = Math.max(0.0, elasticForce + dampingForce);

    if (normalForce == 0.0) {
      return new ContactForce(0.0, 0.0, elasticForce, dampingForce);
    }

    double absSlip = Math.abs(tangentialSlipSpeedMetersPerSecond);
    double stribeckBlend = Math.exp(-absSlip / SLIP_REGULARIZATION_SPEED_MPS);
    double effectiveMu =
        preset.kineticFrictionCoefficient()
            + (preset.staticFrictionCoefficient() - preset.kineticFrictionCoefficient())
                * stribeckBlend;
    double tangentialForce =
        -effectiveMu
            * normalForce
            * Math.tanh(tangentialSlipSpeedMetersPerSecond / SLIP_REGULARIZATION_SPEED_MPS);

    return new ContactForce(normalForce, tangentialForce, elasticForce, dampingForce);
  }

  private static void requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
  }
}
