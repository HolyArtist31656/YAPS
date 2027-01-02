// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.pneumatics;

/**
 * Size of a pneumatic cylinder that air can push both ways.
 *
 * <p>The rod covers part of the piston on one side. At the same pressure the cylinder therefore
 * pulls with less force than it pushes, and pulling in takes less air than pushing out.
 *
 * @param boreMeters diameter of the piston in meters
 * @param rodDiameterMeters diameter of the rod in meters, smaller than the bore
 * @param strokeMeters travel of the rod in meters
 * @param deadVolumeCubicMeters air in the fittings and tubing of each side in cubic meters. It is
 *     filled and lost on every stroke, and must be above 0.
 */
public record DoubleActingCylinder(
    double boreMeters,
    double rodDiameterMeters,
    double strokeMeters,
    double deadVolumeCubicMeters) {

  /** Checks that the sizes are possible. */
  public DoubleActingCylinder {
    requirePositive(boreMeters, "boreMeters");
    requirePositive(rodDiameterMeters, "rodDiameterMeters");
    requirePositive(strokeMeters, "strokeMeters");
    requirePositive(deadVolumeCubicMeters, "deadVolumeCubicMeters");
    if (rodDiameterMeters >= boreMeters) {
      throw new IllegalArgumentException("rodDiameterMeters must be smaller than boreMeters");
    }
  }

  /**
   * Returns the piston area on the cap end, where air pushes the rod out.
   *
   * @return area in square meters
   */
  public double capAreaSquareMeters() {
    return 0.25 * Math.PI * boreMeters * boreMeters;
  }

  /**
   * Returns the piston area on the rod end, where air pulls the rod in. The rod takes up the rest.
   *
   * @return area in square meters
   */
  public double rodEndAreaSquareMeters() {
    return 0.25 * Math.PI * (boreMeters * boreMeters - rodDiameterMeters * rodDiameterMeters);
  }

  /**
   * Returns the air volume on the cap end.
   *
   * @param positionMeters how far the rod is out in meters
   * @return volume in cubic meters, with the dead volume
   */
  public double capVolumeCubicMeters(final double positionMeters) {
    return deadVolumeCubicMeters + capAreaSquareMeters() * positionMeters;
  }

  /**
   * Returns the air volume on the rod end.
   *
   * @param positionMeters how far the rod is out in meters
   * @return volume in cubic meters, with the dead volume
   */
  public double rodEndVolumeCubicMeters(final double positionMeters) {
    return deadVolumeCubicMeters + rodEndAreaSquareMeters() * (strokeMeters - positionMeters);
  }

  /**
   * Returns the force of the air on the rod, without the friction of the seals.
   *
   * @param capGaugePascals pressure above the atmosphere on the cap end in Pa
   * @param rodEndGaugePascals pressure above the atmosphere on the rod end in Pa
   * @return force in N, positive when it pushes the rod out
   */
  public double forceNewtons(final double capGaugePascals, final double rodEndGaugePascals) {
    return capGaugePascals * capAreaSquareMeters() - rodEndGaugePascals * rodEndAreaSquareMeters();
  }

  private static void requirePositive(final double value, final String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0");
    }
  }
}
