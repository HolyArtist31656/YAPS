// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.pneumatics;

/**
 * Pressure of the air tanks of a robot while cylinders use up the air.
 *
 * <p>The air keeps its temperature, so the amount of air is its absolute pressure times its volume,
 * in joules. Real air also cools while it expands, which lowers the pressure a little more for a
 * few seconds. There is no compressor: the pressure only falls until {@link #reset()}.
 */
public final class PneumaticTankDroopModel {

  /** One pound per square inch in pascals. */
  public static final double PASCALS_PER_PSI = 6894.757293168;

  /** Standard atmosphere in pascals. */
  public static final double ATMOSPHERE_PASCALS = 101_325.0;

  /** Volume of one Clippard AVT-32-14 tank: 35 cubic inches, or 5.7355e-4 cubic meters. */
  public static final double CLIPPARD_TANK_CUBIC_METERS = 35.0 * 1.6387064e-5;

  /** Highest stored pressure that FRC allows, above the atmosphere. */
  public static final double MAX_STORED_PSI = 120.0;

  private final double volumeCubicMeters;
  private final double initialAbsolutePascals;
  private double absolutePascals;

  /**
   * Creates filled tanks.
   *
   * @param volumeCubicMeters volume of all tanks together in cubic meters
   * @param initialGaugePascals pressure above the atmosphere at the start, at most 120 psi, in Pa
   */
  public PneumaticTankDroopModel(final double volumeCubicMeters, final double initialGaugePascals) {
    if (!Double.isFinite(volumeCubicMeters) || volumeCubicMeters <= 0.0) {
      throw new IllegalArgumentException("volumeCubicMeters must be finite and > 0");
    }
    if (!(initialGaugePascals >= 0.0 && initialGaugePascals <= MAX_STORED_PSI * PASCALS_PER_PSI)) {
      throw new IllegalArgumentException("initialGaugePascals must be from 0 to 120 psi");
    }
    this.volumeCubicMeters = volumeCubicMeters;
    this.initialAbsolutePascals = initialGaugePascals + ATMOSPHERE_PASCALS;
    this.absolutePascals = initialAbsolutePascals;
  }

  /**
   * Creates Clippard AVT-32-14 tanks at 120 psi.
   *
   * @param count number of tanks, at least 1
   * @return full tanks
   */
  public static PneumaticTankDroopModel ofClippardTanks(final int count) {
    return new PneumaticTankDroopModel(
        count * CLIPPARD_TANK_CUBIC_METERS, MAX_STORED_PSI * PASCALS_PER_PSI);
  }

  /**
   * Takes air out of the tanks. They never fall below the pressure of the atmosphere.
   *
   * @param airJoules amount of air as absolute pressure times volume, at least 0, in J
   * @return amount that the tanks could supply in J
   */
  public double draw(final double airJoules) {
    if (!Double.isFinite(airJoules) || airJoules < 0.0) {
      throw new IllegalArgumentException("airJoules must be finite and >= 0");
    }
    final double drawn =
        StrictMath.min(airJoules, (absolutePascals - ATMOSPHERE_PASCALS) * volumeCubicMeters);
    absolutePascals =
        StrictMath.max(ATMOSPHERE_PASCALS, absolutePascals - drawn / volumeCubicMeters);
    return drawn;
  }

  /** Fills the tanks to the pressure they started with. */
  public void reset() {
    absolutePascals = initialAbsolutePascals;
  }

  /**
   * Returns the volume of all tanks together.
   *
   * @return volume in cubic meters
   */
  public double volumeCubicMeters() {
    return volumeCubicMeters;
  }

  /**
   * Returns the pressure including the atmosphere.
   *
   * @return absolute pressure in Pa
   */
  public double absolutePascals() {
    return absolutePascals;
  }

  /**
   * Returns the pressure that a gauge on the tanks shows.
   *
   * @return pressure above the atmosphere in Pa
   */
  public double gaugePascals() {
    return absolutePascals - ATMOSPHERE_PASCALS;
  }
}
