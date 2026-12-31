// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import yaps.core.field.ArenaFieldConfig.FieldRamp;
import yaps.core.scene.FieldMaterialPreset;

/** Verifies how {@link RampContact} finds ramps and shares the weight between six wheels. */
final class RampContactTest {

  private static final double WEIGHT = 400.0;
  private static final double SPACING = 0.2225;
  private static final double HALF_TRACK = 0.275;
  private static final double RADIUS = 0.0762;

  /** Rises 0.3 m over a run of 0.4 m, so that a face is 0.5 m long. */
  private static final List<FieldRamp> RAMP =
      List.of(new FieldRamp("ramp", 5.0, 2.0, 0.8, 1.0, 0.3, FieldMaterialPreset.HDPE));

  private static double[] share(final double pressX, final double pressY, final double... gaps) {
    double[] loads = new double[6];
    new RampContact(SPACING, HALF_TRACK, 34_000.0).share(WEIGHT, pressX, pressY, gaps, loads);
    return loads;
  }

  @Test
  void aLowerMiddlePairCarriesMoreByTheForceThatSquashesTheDrop() {
    double[] loads = share(0.0, 0.0, 0.0, -0.00178, 0.0, 0.0, -0.00178, 0.0);
    double outer = (0.5 * WEIGHT - 34_000.0 * 0.00178) / 3.0;
    double middle = outer + 34_000.0 * 0.00178;
    assertArrayEquals(new double[] {outer, middle, outer, outer, middle, outer}, loads, 1.0e-6);
  }

  @Test
  void onACrestTheMiddlePairCarriesTheRobotWithOneOtherPair() {
    double[] loads = share(-0.25 * SPACING, 0.0, 0.05, 0.0, 0.05, 0.05, 0.0, 0.05);
    assertArrayEquals(new double[] {0.0, 150.0, 50.0, 0.0, 150.0, 50.0}, loads, 1.0e-6);
  }

  @Test
  void atTheFootOfARampTheMiddlePairHangsInTheAir() {
    double[] loads = share(0.5 * SPACING, 0.0, 0.0, 0.02, 0.0, 0.0, 0.02, 0.0);
    assertArrayEquals(new double[] {150.0, 0.0, 50.0, 150.0, 0.0, 50.0}, loads, 1.0e-6);
  }

  @Test
  void theWheelsAlwaysBalanceTheWeightAndNeverPull() {
    Random random = new Random(7L);
    double[] gaps = new double[6];
    double[] loads = new double[6];
    for (double stiffness : new double[] {5.0e3, 34.0e3, 1.0e9}) {
      RampContact contact = new RampContact(SPACING, HALF_TRACK, stiffness);
      for (int run = 0; run < 20_000; run++) {
        for (int i = 0; i < 6; i++) {
          gaps[i] = 0.1 * random.nextDouble();
        }
        double pressX = SPACING * (1.8 * random.nextDouble() - 0.9);
        double pressY = HALF_TRACK * (1.8 * random.nextDouble() - 0.9);
        contact.share(WEIGHT, pressX, pressY, gaps, loads);
        double sum = 0.0;
        double forward = 0.0;
        double left = 0.0;
        for (int i = 0; i < 6; i++) {
          assertTrue(loads[i] >= 0.0, "load " + loads[i]);
          sum += loads[i];
          forward += loads[i] * (1 - i % 3) * SPACING;
          left += loads[i] * (i < 3 ? HALF_TRACK : -HALF_TRACK);
        }
        assertEquals(WEIGHT, sum, 1.0e-6 * WEIGHT);
        assertEquals(WEIGHT * pressX, forward, 1.0e-4 * WEIGHT);
        assertEquals(WEIGHT * pressY, left, 1.0e-4 * WEIGHT);
      }
    }
  }

  @Test
  void aRobotWithoutWeightLoadsNoWheel() {
    double[] none = new double[6];
    for (double gap : new double[] {-0.01, 0.0, 0.05}) {
      double[] loads = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
      double[] gaps = {gap, gap, gap, gap, gap, gap};
      new RampContact(SPACING, HALF_TRACK, 34_000.0).share(0.0, 0.0, 0.0, gaps, loads);
      assertArrayEquals(none, loads);
    }
  }

  @Test
  void theSpringsNeedPositiveSizes() {
    for (double wrong : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(
          IllegalArgumentException.class, () -> new RampContact(wrong, HALF_TRACK, 34_000.0));
      assertThrows(IllegalArgumentException.class, () -> new RampContact(SPACING, wrong, 34_000.0));
      assertThrows(
          IllegalArgumentException.class, () -> new RampContact(SPACING, HALF_TRACK, wrong));
    }
  }

  @Test
  void theClearanceIsMeasuredFromTheFaceAndFromTheCrest() {
    // Halfway up the face, then moved off along its normal of 0.6 and 0.8.
    double hubX = 5.0 - 0.2 - 0.6 * (RADIUS + 0.01);
    double hubZ = 0.15 + 0.8 * (RADIUS + 0.01);
    assertEquals(0.01, RampContact.rampClearance(RAMP, RADIUS, hubX, 2.0, hubZ), 1.0e-12);
    double mirrored = 10.0 - hubX;
    assertEquals(0.01, RampContact.rampClearance(RAMP, RADIUS, mirrored, 2.0, hubZ), 1.0e-12);
    double overCrest = 0.3 + RADIUS - 0.002;
    assertEquals(-0.002, RampContact.rampClearance(RAMP, RADIUS, 5.0, 2.0, overCrest), 1.0e-12);
  }

  @Test
  void beyondTheFootAndTheSidesThereIsNoRamp() {
    double none = Double.POSITIVE_INFINITY;
    assertEquals(none, RampContact.rampClearance(RAMP, RADIUS, 4.4, 2.0, RADIUS));
    assertEquals(none, RampContact.rampClearance(RAMP, RADIUS, 5.0, 2.6, RADIUS));
    assertEquals(none, RampContact.rampClearance(List.of(), RADIUS, 5.0, 2.0, RADIUS));
  }
}
