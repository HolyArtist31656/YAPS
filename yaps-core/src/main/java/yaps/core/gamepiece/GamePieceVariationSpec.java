// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;

/**
 * Seeded ball-to-ball variation of arena game pieces.
 *
 * <p>Both values are factors on the nominal ball, drawn uniformly once per ball when the world is
 * created. Stepping the world draws nothing. The default, {@link #none()}, leaves every ball
 * nominal.
 *
 * <p>Stiffness acts where two balls touch and where a ball touches the carpet. Walls, ramps and
 * nets use the response of their own material for every ball. The damping ratio does not change, so
 * a stiffer ball has a shorter contact but about the same bounce.
 *
 * @param minMassScale smallest mass factor
 * @param maxMassScale largest mass factor
 * @param minStiffnessScale smallest contact stiffness factor
 * @param maxStiffnessScale largest contact stiffness factor
 */
public record GamePieceVariationSpec(
    double minMassScale, double maxMassScale, double minStiffnessScale, double maxStiffnessScale) {

  private static final GamePieceVariationSpec NONE = new GamePieceVariationSpec(1.0, 1.0, 1.0, 1.0);

  /** Keeps these draws apart from the CAN bus and IMU streams, which use the same world seed. */
  private static final long SEED_SALT = 0x4655454C42414C4CL;

  /**
   * Factors drawn for one ball.
   *
   * @param massScale mass factor
   * @param stiffnessScale contact stiffness factor
   */
  public record Sample(double massScale, double stiffnessScale) {}

  /** Validates that both ranges are positive, finite and ordered. */
  public GamePieceVariationSpec {
    validateRange("massScale", minMassScale, maxMassScale);
    validateRange("stiffnessScale", minStiffnessScale, maxStiffnessScale);
  }

  /**
   * Returns the default without any variation.
   *
   * @return specification that keeps every ball nominal
   */
  public static GamePieceVariationSpec none() {
    return NONE;
  }

  /**
   * Returns production spread and storage aging of foam balls, measured on the 2026 FUEL ball.
   *
   * <p>For a nominal {@link ProjectileAerodynamicsPreset#FUEL_SPHERE} mass, balls weigh 0.203 kg
   * (FuelSim) to 0.227 kg (maple-sim). In the <a
   * href="https://community.firstinspires.org/hubfs/blog/frc/2026-scoring-element-whitepaper-am.pdf">AndyMark
   * and FIRST scoring element report</a> (rev. Aug. 2026), balls rejected as too light averaged
   * 0.200 kg and those rejected as too heavy 0.227 kg.
   *
   * <p>Stiffness is 1.00 to 1.10 times nominal. The same report found that all 20 retested balls
   * had stiffened by at least 10 percent after months in storage, and its Figure 10 shows larger
   * shifts for most of them. For a field of old balls, use a specification with a higher range.
   *
   * @return production and aging variation
   */
  public static GamePieceVariationSpec foamBallProductionAndAging() {
    double nominal = ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms();
    return new GamePieceVariationSpec(0.203 / nominal, 0.227 / nominal, 1.00, 1.10);
  }

  /**
   * Returns the same as {@link #foamBallProductionAndAging()}.
   *
   * @return production and aging variation
   * @deprecated Use {@link #foamBallProductionAndAging()}.
   */
  @Deprecated
  @SuppressWarnings("InlineMeSuggester") // @InlineMe would add a dependency.
  public static GamePieceVariationSpec rebuiltProductionAndAging() {
    return foamBallProductionAndAging();
  }

  /**
   * Returns whether every ball is nominal.
   *
   * @return {@code true} when nothing varies
   */
  public boolean isNone() {
    return equals(NONE);
  }

  /**
   * Draws the factors of every ball. The same seed always gives the same list, and a larger count
   * only appends to it.
   *
   * @param count number of balls
   * @param seed world seed
   * @return one sample per ball
   */
  public List<Sample> sample(final int count, final long seed) {
    SplittableRandom random = new SplittableRandom(seed ^ SEED_SALT);
    List<Sample> samples = new ArrayList<>(count);
    for (int i = 0; i < count; i++) {
      samples.add(
          new Sample(
              lerp(minMassScale, maxMassScale, random.nextDouble()),
              lerp(minStiffnessScale, maxStiffnessScale, random.nextDouble())));
    }
    return List.copyOf(samples);
  }

  private static double lerp(final double min, final double max, final double fraction) {
    return min + (max - min) * fraction;
  }

  private static void validateRange(final String field, final double min, final double max) {
    if (!(min > 0.0 && max >= min && Double.isFinite(max))) {
      throw new IllegalArgumentException(field + " range must be positive, finite and ordered");
    }
  }
}
