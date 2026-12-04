// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

/** Unilateral tension-only climber cable and winch drum model with zero compressive resistance. */
public final class UnilateralClimberCableModel {

  private final double axialStiffnessNewtonsPerMeter;
  private final double axialDampingNewtonsPerMeterPerSecond;
  private final double drumRadiusMeters;
  private final double maxBreakingTensionNewtons;

  /**
   * Evaluated cable tension state.
   *
   * @param tensionNewtons unilateral tensile load in newtons (always &gt;= 0)
   * @param extensionMeters elastic stretch beyond free unspooled length in meters
   * @param drumTorqueNewtonMeters torque reflected back onto the winch drum in newton-meters
   * @param taut whether the cable is carrying positive tensile load
   */
  public record CableTensionResult(
      double tensionNewtons, double extensionMeters, double drumTorqueNewtonMeters, boolean taut) {}

  /**
   * Creates a unilateral climber cable model.
   *
   * @param axialStiffnessNewtonsPerMeter axial cable stiffness in newtons per meter
   * @param axialDampingNewtonsPerMeterPerSecond axial damping coefficient in N*s/m
   * @param drumRadiusMeters effective winch drum wrap radius in meters
   * @param maxBreakingTensionNewtons maximum allowable tensile load in newtons
   */
  public UnilateralClimberCableModel(
      final double axialStiffnessNewtonsPerMeter,
      final double axialDampingNewtonsPerMeterPerSecond,
      final double drumRadiusMeters,
      final double maxBreakingTensionNewtons) {
    requirePositiveFinite(axialStiffnessNewtonsPerMeter, "axialStiffnessNewtonsPerMeter");
    requireNonNegativeFinite(
        axialDampingNewtonsPerMeterPerSecond, "axialDampingNewtonsPerMeterPerSecond");
    requirePositiveFinite(drumRadiusMeters, "drumRadiusMeters");
    requirePositiveFinite(maxBreakingTensionNewtons, "maxBreakingTensionNewtons");
    this.axialStiffnessNewtonsPerMeter = axialStiffnessNewtonsPerMeter;
    this.axialDampingNewtonsPerMeterPerSecond = axialDampingNewtonsPerMeterPerSecond;
    this.drumRadiusMeters = drumRadiusMeters;
    this.maxBreakingTensionNewtons = maxBreakingTensionNewtons;
  }

  /**
   * Evaluates cable tension and reflected drum torque for the current anchor span.
   *
   * @param freeLengthMeters unspooled unstressed cable length in meters
   * @param currentSpanMeters straight-line distance between winch exit and hook anchor in meters
   * @param spanRateMetersPerSecond rate of change of anchor span in meters per second
   * @return unilateral cable tension and drum torque result
   */
  public CableTensionResult evaluate(
      final double freeLengthMeters,
      final double currentSpanMeters,
      final double spanRateMetersPerSecond) {
    requireNonNegativeFinite(freeLengthMeters, "freeLengthMeters");
    requireNonNegativeFinite(currentSpanMeters, "currentSpanMeters");
    requireFinite(spanRateMetersPerSecond, "spanRateMetersPerSecond");

    double extension = currentSpanMeters - freeLengthMeters;
    if (extension <= 0.0) {
      return new CableTensionResult(0.0, 0.0, 0.0, false);
    }

    double rawTension =
        axialStiffnessNewtonsPerMeter * extension
            + axialDampingNewtonsPerMeterPerSecond * spanRateMetersPerSecond;
    double tension = Math.max(0.0, Math.min(maxBreakingTensionNewtons, rawTension));
    double drumTorque = tension * drumRadiusMeters;
    return new CableTensionResult(tension, extension, drumTorque, tension > 0.0);
  }

  private static void requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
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
