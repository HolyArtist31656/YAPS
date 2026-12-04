// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Objects;

/**
 * Physical contact material properties mapped to MuJoCo geom friction and soft-constraint
 * compliance parameters.
 *
 * @param name descriptive material identifier
 * @param slidingFriction Coulomb sliding friction coefficient
 * @param torsionalFriction torsional scrub friction coefficient
 * @param rollingFriction rolling resistance coefficient
 * @param contactTimeConstantSeconds MuJoCo {@code solref} time constant in seconds
 * @param contactDampingRatio MuJoCo {@code solref} damping ratio (1.0 = critically damped)
 */
public record SurfaceMaterial(
    String name,
    double slidingFriction,
    double torsionalFriction,
    double rollingFriction,
    double contactTimeConstantSeconds,
    double contactDampingRatio) {

  /** Shaw Philadelphia Commercial Neyland II 20 low-pile FRC competition carpet baseline. */
  public static final SurfaceMaterial FRC_CARPET =
      new SurfaceMaterial("frc_carpet", 1.0, 0.02, 0.002, 0.008, 1.0);

  /** Smooth polycarbonate perimeter guardrail or scoring chute surface. */
  public static final SurfaceMaterial POLYCARBONATE =
      new SurfaceMaterial("polycarbonate", 0.35, 0.005, 0.0005, 0.004, 1.0);

  /** Rigid 6061 aluminum field truss or structural frame surface. */
  public static final SurfaceMaterial ALUMINUM =
      new SurfaceMaterial("aluminum", 0.45, 0.005, 0.0005, 0.003, 1.0);

  /** Low-friction HDPE ramp or slide surface. */
  public static final SurfaceMaterial HDPE =
      new SurfaceMaterial("hdpe", 0.25, 0.004, 0.0004, 0.004, 1.0);

  /** Closed-cell foam game piece or robot bumper contact compliance baseline. */
  public static final SurfaceMaterial FOAM =
      new SurfaceMaterial("foam", 0.65, 0.015, 0.003, 0.015, 0.85);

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
