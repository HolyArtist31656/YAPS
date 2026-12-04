// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

/**
 * Immutable 3D vector in right-handed NWU coordinates (+X forward, +Y left, +Z up).
 *
 * @param x x component
 * @param y y component
 * @param z z component
 */
public record AerodynamicVector(double x, double y, double z) {

  /** Zero vector constant. */
  public static final AerodynamicVector ZERO = new AerodynamicVector(0.0, 0.0, 0.0);

  /** Validates that all vector components are finite. */
  public AerodynamicVector {
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
      throw new IllegalArgumentException("Vector components must be finite");
    }
  }

  /**
   * Returns the sum of this vector and another vector.
   *
   * @param other vector to add
   * @return component-wise sum
   */
  public AerodynamicVector add(final AerodynamicVector other) {
    return new AerodynamicVector(x + other.x, y + other.y, z + other.z);
  }

  /**
   * Returns this vector scaled by a finite scalar.
   *
   * @param factor scalar multiplier
   * @return scaled vector
   */
  public AerodynamicVector scale(final double factor) {
    return new AerodynamicVector(x * factor, y * factor, z * factor);
  }

  /**
   * Returns the right-handed cross product {@code this x other}.
   *
   * @param other right-hand operand
   * @return cross-product vector
   */
  public AerodynamicVector cross(final AerodynamicVector other) {
    return new AerodynamicVector(
        y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x);
  }

  /**
   * Returns the Euclidean norm of this vector.
   *
   * @return vector magnitude
   */
  public double magnitude() {
    return Math.sqrt(x * x + y * y + z * z);
  }
}
