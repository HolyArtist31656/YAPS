// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Locale;
import java.util.Objects;

/**
 * Physical contact material properties mapped to MuJoCo geom friction and soft-constraint
 * compliance parameters.
 *
 * <p>This is the only place that holds contact numbers. {@link FieldMaterialPreset} names the
 * materials used on a field and reads its values from here.
 *
 * <p>For the field surfaces, the time constant and damping ratio describe how a {@code FUEL} ball
 * responds when it hits that surface, tuned in MuJoCo 4.1.0 at the 2 ms arena step. The flex of
 * walls, funnel panels and nets is not part of the contact. It belongs to the sprung joints of
 * {@code ArenaFieldConfig}.
 *
 * <p>{@link #STEEL} and {@link #CHAIN} are for parts that carry a robot, so they are not tuned for
 * a ball. Their contact is stiff and does not bounce. On the softer contact of {@link #ALUMINUM}, a
 * hook creeps along a sloping bar that friction should hold it on.
 *
 * @param name descriptive material identifier
 * @param slidingFriction Coulomb sliding friction coefficient
 * @param torsionalFriction torsional friction coefficient in meters
 * @param rollingFriction rolling friction coefficient in meters
 * @param contactTimeConstantSeconds MuJoCo {@code solref} time constant in seconds
 * @param contactDampingRatio MuJoCo {@code solref} damping ratio (1.0 = critically damped)
 * @param minImpedance MuJoCo {@code solimp} impedance at first touch, in (0, 1)
 * @param maxImpedance MuJoCo {@code solimp} impedance at full depth, in (0, 1)
 * @param impedanceWidthMeters penetration over which the impedance rises to its maximum
 */
public record SurfaceMaterial(
    String name,
    double slidingFriction,
    double torsionalFriction,
    double rollingFriction,
    double contactTimeConstantSeconds,
    double contactDampingRatio,
    double minImpedance,
    double maxImpedance,
    double impedanceWidthMeters) {

  private static final double DEFAULT_MIN_IMPEDANCE = 0.9;
  private static final double DEFAULT_MAX_IMPEDANCE = 0.95;
  private static final double DEFAULT_IMPEDANCE_WIDTH_METERS = 0.001;

  // Walls, ramps, nets and FUEL are nearly rigid at first touch. With MuJoCo's defaults on all of
  // them, a ball pinched by a robot sinks in deeper and slips free much faster.
  private static final double FIELD_MIN_IMPEDANCE = 0.95;
  private static final double FIELD_MAX_IMPEDANCE = 0.99;

  /**
   * Shaw Philadelphia Commercial Neyland II 20 low-pile FRC competition carpet.
   *
   * <p>A {@code FUEL} ball dropped from 1 m rebounds with a restitution of about 0.65, the drop
   * test ratio {@code sqrt(22 / 51.5)} used by FuelSim, and rolls to a stop at about 0.95 m/s^2.
   *
   * <p>It keeps MuJoCo's default impedance. The higher one of the other surfaces gives the same
   * bounce, but doubles the solver time of a full field of resting balls.
   */
  public static final SurfaceMaterial FRC_CARPET =
      new SurfaceMaterial("frc_carpet", 1.0, 0.025, 0.010, 0.036, 0.138);

  /** Smooth polycarbonate perimeter guardrail, Hub funnel panel or scoring chute surface. */
  public static final SurfaceMaterial POLYCARBONATE =
      fieldMaterial("polycarbonate", 0.35, 0.005, 0.002, 0.024, 0.138);

  /** Rigid 6061 aluminum field truss or structural frame surface. */
  public static final SurfaceMaterial ALUMINUM =
      fieldMaterial("aluminum", 0.45, 0.005, 0.003, 0.024, 0.138);

  /**
   * Steel bar, pipe or cage that robots hang from.
   *
   * <p>The friction is close to published values for steel sliding on dry steel, 0.42 to 0.57.
   * Paint and the material of the hook change it, and it was not measured for YAPS.
   */
  public static final SurfaceMaterial STEEL =
      fieldMaterial("steel", 0.45, 0.005, 0.002, 0.004, 1.0);

  /** Steel chain that robots hang from. The friction is a guess, a little below {@link #STEEL}. */
  public static final SurfaceMaterial CHAIN =
      fieldMaterial("chain", 0.40, 0.005, 0.002, 0.004, 1.0);

  /** Low-friction HDPE plastic of ramps, such as the 2026 Bumps, and of slides. */
  public static final SurfaceMaterial HDPE =
      fieldMaterial("hdpe", 0.22, 0.004, 0.002, 0.024, 0.138);

  /** Carpeted plywood of a driveable ramp. It bounces like carpet. */
  public static final SurfaceMaterial PLYWOOD_BUMP =
      fieldMaterial("plywood_bump", 0.72, 0.010, 0.005, 0.036, 0.138);

  /** Energy-absorbing Hub backstop netting. FuelSim uses a restitution of 0.2 here. */
  public static final SurfaceMaterial NETTING =
      fieldMaterial("netting", 0.80, 0.010, 0.010, 0.0067, 0.60);

  /** Closed-cell foam game piece or robot bumper contact compliance baseline. */
  public static final SurfaceMaterial FOAM =
      new SurfaceMaterial("foam", 0.65, 0.015, 0.003, 0.015, 0.85);

  /**
   * High-density foam of the 2026 REBUILT {@code FUEL} ball. Between two balls it gives a
   * restitution of about 0.50, the value used by FuelSim.
   */
  public static final SurfaceMaterial FUEL_FOAM =
      fieldMaterial("fuel_foam", 0.55, 0.005, 0.0001, 0.026, 0.255);

  /** Validates all physical material coefficients fail-closed. */
  public SurfaceMaterial {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    validateNonNegativeFinite("slidingFriction", slidingFriction);
    validateNonNegativeFinite("torsionalFriction", torsionalFriction);
    validateNonNegativeFinite("rollingFriction", rollingFriction);
    validatePositiveFinite("contactTimeConstantSeconds", contactTimeConstantSeconds);
    validatePositiveFinite("contactDampingRatio", contactDampingRatio);
    validatePositiveFinite("minImpedance", minImpedance);
    validatePositiveFinite("impedanceWidthMeters", impedanceWidthMeters);
    if (!(maxImpedance >= minImpedance && maxImpedance < 1.0)) {
      throw new IllegalArgumentException("maxImpedance must be in [minImpedance, 1)");
    }
  }

  /**
   * Creates a material with MuJoCo's default contact impedance.
   *
   * @param name descriptive material identifier
   * @param slidingFriction Coulomb sliding friction coefficient
   * @param torsionalFriction torsional friction coefficient in meters
   * @param rollingFriction rolling friction coefficient in meters
   * @param contactTimeConstantSeconds MuJoCo {@code solref} time constant in seconds
   * @param contactDampingRatio MuJoCo {@code solref} damping ratio (1.0 = critically damped)
   */
  public SurfaceMaterial(
      final String name,
      final double slidingFriction,
      final double torsionalFriction,
      final double rollingFriction,
      final double contactTimeConstantSeconds,
      final double contactDampingRatio) {
    this(
        name,
        slidingFriction,
        torsionalFriction,
        rollingFriction,
        contactTimeConstantSeconds,
        contactDampingRatio,
        DEFAULT_MIN_IMPEDANCE,
        DEFAULT_MAX_IMPEDANCE,
        DEFAULT_IMPEDANCE_WIDTH_METERS);
  }

  /**
   * Returns this material with another sliding friction, for example the carpet value of a season
   * field manifest.
   *
   * @param newSlidingFriction Coulomb sliding friction coefficient
   * @return copy with the given sliding friction
   */
  public SurfaceMaterial withSlidingFriction(final double newSlidingFriction) {
    return new SurfaceMaterial(
        name,
        newSlidingFriction,
        torsionalFriction,
        rollingFriction,
        contactTimeConstantSeconds,
        contactDampingRatio,
        minImpedance,
        maxImpedance,
        impedanceWidthMeters);
  }

  /**
   * Returns this material with its contact stiffness multiplied by a factor.
   *
   * <p>The damping ratio stays the same, so the restitution does too. Contact stiffness scales with
   * the inverse square of the time constant.
   *
   * @param stiffnessScale positive stiffness multiplier
   * @return copy with the scaled stiffness
   */
  public SurfaceMaterial withStiffnessScale(final double stiffnessScale) {
    validatePositiveFinite("stiffnessScale", stiffnessScale);
    return new SurfaceMaterial(
        name,
        slidingFriction,
        torsionalFriction,
        rollingFriction,
        contactTimeConstantSeconds / Math.sqrt(stiffnessScale),
        contactDampingRatio,
        minImpedance,
        maxImpedance,
        impedanceWidthMeters);
  }

  /**
   * Returns the MuJoCo geom {@code friction} attribute value (sliding, torsional, rolling).
   *
   * @return friction attribute value
   */
  public String friction() {
    return String.format(
        Locale.ROOT, "%.6f %.6f %.6f", slidingFriction, torsionalFriction, rollingFriction);
  }

  /**
   * Returns the MuJoCo {@code solref} attribute value (time constant, damping ratio).
   *
   * @return solref attribute value
   */
  public String solref() {
    return String.format(Locale.ROOT, "%.6f %.6f", contactTimeConstantSeconds, contactDampingRatio);
  }

  /**
   * Returns the MuJoCo {@code solimp} attribute value (minimum, maximum, width).
   *
   * @return solimp attribute value
   */
  public String solimp() {
    return String.format(
        Locale.ROOT, "%.6f %.6f %.6f", minImpedance, maxImpedance, impedanceWidthMeters);
  }

  /**
   * Returns the {@code friction}, {@code solref} and {@code solimp} attributes of a geom made of
   * this material.
   *
   * @return MJCF geom attributes, without leading or trailing space
   */
  public String contactAttributes() {
    return "friction=\""
        + friction()
        + "\" solref=\""
        + solref()
        + "\" solimp=\""
        + solimp()
        + "\"";
  }

  private static SurfaceMaterial fieldMaterial(
      final String name,
      final double slidingFriction,
      final double torsionalFriction,
      final double rollingFriction,
      final double contactTimeConstantSeconds,
      final double contactDampingRatio) {
    return new SurfaceMaterial(
        name,
        slidingFriction,
        torsionalFriction,
        rollingFriction,
        contactTimeConstantSeconds,
        contactDampingRatio,
        FIELD_MIN_IMPEDANCE,
        FIELD_MAX_IMPEDANCE,
        DEFAULT_IMPEDANCE_WIDTH_METERS);
  }

  private static void validateNonNegativeFinite(final String field, final double value) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(field + " must be finite and non-negative");
    }
  }

  private static void validatePositiveFinite(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
