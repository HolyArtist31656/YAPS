// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import java.util.Objects;

/**
 * Verified FRC swerve wheel geometry and Shaw Neyland II competition carpet friction parameters.
 *
 * @param name descriptive wheel preset identifier
 * @param radiusMeters effective wheel radius in meters
 * @param treadWidthMeters contact-patch tread width in meters
 * @param contactPatchLengthMeters nominal longitudinal contact-patch length in meters
 * @param staticFrictionLongitudinal static longitudinal COF on FRC loop-pile carpet
 * @param kineticFrictionLongitudinal kinetic longitudinal COF during wheelspin
 * @param staticFrictionLateral static lateral COF perpendicular to wheel rolling direction
 * @param kineticFrictionLateral kinetic lateral COF during sideways skid
 * @param scrubFrictionCoefficient effective yaw scrub friction coefficient during azimuth steer
 */
public record SwerveWheelPreset(
    String name,
    double radiusMeters,
    double treadWidthMeters,
    double contactPatchLengthMeters,
    double staticFrictionLongitudinal,
    double kineticFrictionLongitudinal,
    double staticFrictionLateral,
    double kineticFrictionLateral,
    double scrubFrictionCoefficient) {

  /** Fresh 4.0 in OD x 1.5 in W Colson Performa wheel on Shaw Neyland II FRC carpet. */
  public static final SwerveWheelPreset COLSON_PERFORMA_FRESH =
      new SwerveWheelPreset(
          "colson_performa_fresh", 0.0508, 0.0381, 0.025, 0.95, 0.82, 0.90, 0.78, 0.85);

  /** Worn 4.0 in OD Colson Performa wheel after heavy event wear on FRC carpet. */
  public static final SwerveWheelPreset COLSON_PERFORMA_WORN =
      new SwerveWheelPreset(
          "colson_performa_worn", 0.0500, 0.0381, 0.024, 0.65, 0.55, 0.62, 0.52, 0.60);

  /** Fresh 4.0 in OD x 1.5 in W aluminum billet wheel with Blue Nitrile tread on FRC carpet. */
  public static final SwerveWheelPreset BILLET_BLUE_NITRILE =
      new SwerveWheelPreset(
          "billet_blue_nitrile", 0.0508, 0.0381, 0.026, 1.15, 0.98, 1.08, 0.92, 1.00);

  /** High-grip 4.0 in OD billet wheel with molded/TPU lugs mechanically interlocking carpet. */
  public static final SwerveWheelPreset BILLET_SPIKE_TREAD =
      new SwerveWheelPreset(
          "billet_spike_tread", 0.0508, 0.0381, 0.028, 1.65, 1.35, 1.50, 1.25, 1.30);

  /** Standard 6.0 in OD AndyMark Hi-Grip traction wheel on FRC carpet. */
  public static final SwerveWheelPreset ANDYMARK_HIGRIP =
      new SwerveWheelPreset("andymark_higrip", 0.0762, 0.0254, 0.030, 0.98, 0.85, 0.92, 0.80, 0.85);

  /** Validates all physical wheel dimensions and friction coefficients fail-closed. */
  public SwerveWheelPreset {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositive("radiusMeters", radiusMeters);
    requirePositive("treadWidthMeters", treadWidthMeters);
    requirePositive("contactPatchLengthMeters", contactPatchLengthMeters);
    requirePositive("staticFrictionLongitudinal", staticFrictionLongitudinal);
    requirePositive("kineticFrictionLongitudinal", kineticFrictionLongitudinal);
    requirePositive("staticFrictionLateral", staticFrictionLateral);
    requirePositive("kineticFrictionLateral", kineticFrictionLateral);
    requirePositive("scrubFrictionCoefficient", scrubFrictionCoefficient);
  }

  /**
   * Computes the effective scrub moment arm {@code R_eff = (1/3) * sqrt(L^2 + W^2)} for a uniform
   * rectangular contact patch.
   *
   * @return effective scrub radius in meters
   */
  public double effectiveScrubRadiusMeters() {
    return StrictMath.hypot(contactPatchLengthMeters, treadWidthMeters) / 3.0;
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
