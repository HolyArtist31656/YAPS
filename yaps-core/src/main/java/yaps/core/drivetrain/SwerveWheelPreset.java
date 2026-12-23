// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import java.util.Objects;

/**
 * FRC swerve wheel geometry and tire-to-carpet friction parameters.
 *
 * <p><b>Where the numbers come from.</b> Presets that name the Spectrum 3847 pull tests use the
 * static coefficient recorded in maple-sim's {@code COTS.java} (commit {@code 1b1e8ea}), which
 * credits the Spectrum 3847 2024 build blog. Those tests give one static value per tread. The
 * kinetic, lateral and scrub values are estimates, scaled by the same ratios as {@link
 * #BILLET_BLUE_NITRILE}.
 *
 * <p>All other presets are engineering estimates with no recorded measurement behind them. Carpet
 * condition and tread wear change grip a lot, so measure your own wheel when traction matters.
 *
 * <p>Every radius is nominal. {@code RobotSimConfig.withWheel(...)} takes over {@code
 * radiusMeters}, and {@code withWheelRadius(...)} can replace it. The older {@code
 * RobotSimulationConfig} ignores it and only uses its own {@code wheelRadiusMeters}.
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

  // Friction ratios of BILLET_BLUE_NITRILE relative to its static longitudinal value.
  private static final double KINETIC_LONGITUDINAL_RATIO = 0.98 / 1.15;
  private static final double STATIC_LATERAL_RATIO = 1.08 / 1.15;
  private static final double KINETIC_LATERAL_RATIO = 0.92 / 1.15;
  private static final double SCRUB_RATIO = 1.00 / 1.15;

  /**
   * Fresh 4.0 in OD x 1.5 in W Colson Performa wheel. Engineering estimate. The Spectrum 3847 pull
   * test measured a static coefficient of 0.899 for Colson wheels.
   */
  public static final SwerveWheelPreset COLSON_PERFORMA_FRESH =
      new SwerveWheelPreset(
          "colson_performa_fresh", 0.0508, 0.0381, 0.025, 0.95, 0.82, 0.90, 0.78, 0.85);

  /** Worn 4.0 in OD Colson Performa wheel after heavy event wear. Engineering estimate. */
  public static final SwerveWheelPreset COLSON_PERFORMA_WORN =
      new SwerveWheelPreset(
          "colson_performa_worn", 0.0500, 0.0381, 0.024, 0.65, 0.55, 0.62, 0.52, 0.60);

  /**
   * Fresh 4.0 in OD x 1.5 in W aluminum billet wheel with Blue Nitrile tread. This is the default
   * wheel and a conservative engineering estimate. The Spectrum 3847 pull test measured 1.542 for
   * the same tread; use {@link #BILLET_BLUE_NITRILE_PULL_TESTED} for that value.
   */
  public static final SwerveWheelPreset BILLET_BLUE_NITRILE =
      new SwerveWheelPreset(
          "billet_blue_nitrile", 0.0508, 0.0381, 0.026, 1.15, 0.98, 1.08, 0.92, 1.00);

  /** Blue Nitrile roughtop tread. Spectrum 3847 pull test: 1.542. */
  public static final SwerveWheelPreset BILLET_BLUE_NITRILE_PULL_TESTED =
      fromPullTest("billet_blue_nitrile_pull_tested", 1.542);

  /**
   * The same object as {@link #BILLET_BLUE_NITRILE_PULL_TESTED}.
   *
   * @deprecated Use {@link #BILLET_BLUE_NITRILE_PULL_TESTED}. Spectrum 3847 measured the tread and
   *     does not make it.
   */
  @Deprecated
  public static final SwerveWheelPreset BILLET_BLUE_NITRILE_SPECTRUM =
      BILLET_BLUE_NITRILE_PULL_TESTED;

  /** Stock neoprene tread of SDS MK4 and MK4i modules. Spectrum 3847 pull test: 1.426. */
  public static final SwerveWheelPreset NEOPRENE_TREAD = fromPullTest("neoprene_tread", 1.426);

  /** VEXpro VexGrip V2 wheel. Spectrum 3847 pull test: 1.916. */
  public static final SwerveWheelPreset VEX_GRIP_V2 = fromPullTest("vex_grip_v2", 1.916);

  /** Printed TPU 90A tire designed by Team 88. Spectrum 3847 pull test: 2.106. */
  public static final SwerveWheelPreset PRINTED_TPU_90A = fromPullTest("printed_tpu_90a", 2.106);

  /**
   * High-grip 4.0 in OD billet wheel with molded lugs that interlock with carpet. Engineering
   * estimate.
   */
  public static final SwerveWheelPreset BILLET_SPIKE_TREAD =
      new SwerveWheelPreset(
          "billet_spike_tread", 0.0508, 0.0381, 0.028, 1.65, 1.35, 1.50, 1.25, 1.30);

  /** Standard 6.0 in OD AndyMark Hi-Grip traction wheel. Engineering estimate. */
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

  /** Builds a nominal 4.0 in OD x 1.5 in W wheel around one measured static coefficient. */
  private static SwerveWheelPreset fromPullTest(final String name, final double staticFriction) {
    return new SwerveWheelPreset(
        name,
        0.0508,
        0.0381,
        0.026,
        staticFriction,
        staticFriction * KINETIC_LONGITUDINAL_RATIO,
        staticFriction * STATIC_LATERAL_RATIO,
        staticFriction * KINETIC_LATERAL_RATIO,
        staticFriction * SCRUB_RATIO);
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
