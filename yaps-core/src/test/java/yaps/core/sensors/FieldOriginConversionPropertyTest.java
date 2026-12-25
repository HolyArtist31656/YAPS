// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Checks the field-origin conversions against rotation matrices that this test computes itself.
 *
 * <p>Every trial uses a new field size, so swapping length and width or dropping half a field
 * cannot cancel out. Rotations are compared as matrices, because a quaternion and its negative are
 * the same rotation.
 */
final class FieldOriginConversionPropertyTest {

  private static final long SEED = 0x59415053_2027L;
  private static final int TRIALS = 500;
  private static final double TOLERANCE = 1.0e-9;

  private record Trial(double length, double width, TelemetryPose blue, String label) {
    AdvantageScopePoseBridge bridge() {
      return new AdvantageScopePoseBridge(length, width);
    }
  }

  private interface Check {
    void run(Trial trial, SplittableRandom random);
  }

  private static void forAll(final Check check) {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      double length = random.nextDouble(10.0, 20.0);
      double width = random.nextDouble(5.0, 9.5);
      TelemetryPose blue = randomPose(random, length, width);
      check.run(new Trial(length, width, blue, "trial " + i + ": " + blue), random);
    }
  }

  private static TelemetryPose randomPose(
      final SplittableRandom random, final double length, final double width) {
    double qw = random.nextDouble(-1.0, 1.0);
    double qx = random.nextDouble(-1.0, 1.0);
    double qy = random.nextDouble(-1.0, 1.0);
    double qz = random.nextDouble(-1.0, 1.0);
    double norm = Math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm < 0.1) {
      return randomPose(random, length, width);
    }
    return new TelemetryPose(
        random.nextDouble(0.0, length),
        random.nextDouble(0.0, width),
        random.nextDouble(0.0, 2.0),
        qw / norm,
        qx / norm,
        qy / norm,
        qz / norm);
  }

  /** Body axes as columns, in the frame of the pose. */
  private static double[][] matrix(final TelemetryPose pose) {
    double w = pose.qw();
    double x = pose.qx();
    double y = pose.qy();
    double z = pose.qz();
    return new double[][] {
      {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
      {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
      {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}
    };
  }

  private static void assertMatrix(
      final double[][] expected, final TelemetryPose actual, final String label) {
    double[][] rotation = matrix(actual);
    for (int row = 0; row < 3; row++) {
      assertArrayEquals(expected[row], rotation[row], TOLERANCE, label + ", row " + row);
    }
  }

  /** Turning the frame by 180 degrees around Z negates the X and Y rows. */
  private static double[][] turned(final double[][] rotation) {
    double[][] out = new double[3][3];
    for (int col = 0; col < 3; col++) {
      out[0][col] = -rotation[0][col];
      out[1][col] = -rotation[1][col];
      out[2][col] = rotation[2][col];
    }
    return out;
  }

  @Test
  void centerRedStartsInTheMiddleAndPointsAwayFromTheRedWall() {
    forAll(
        (trial, random) -> {
          TelemetryPose actual = trial.bridge().toCenterRed(trial.blue());
          assertEquals(
              0.5 * trial.length() - trial.blue().xMeters(),
              actual.xMeters(),
              TOLERANCE,
              trial.label());
          assertEquals(
              0.5 * trial.width() - trial.blue().yMeters(),
              actual.yMeters(),
              TOLERANCE,
              trial.label());
          assertEquals(trial.blue().zMeters(), actual.zMeters(), TOLERANCE, trial.label());
          assertMatrix(turned(matrix(trial.blue())), actual, trial.label());
        });
  }

  @Test
  void centerMovesTheOriginWithoutTurningIt() {
    forAll(
        (trial, random) -> {
          TelemetryPose actual = trial.bridge().toCenterOrigin(trial.blue());
          assertEquals(
              trial.blue().xMeters() - 0.5 * trial.length(),
              actual.xMeters(),
              TOLERANCE,
              trial.label());
          assertEquals(
              trial.blue().yMeters() - 0.5 * trial.width(),
              actual.yMeters(),
              TOLERANCE,
              trial.label());
          assertEquals(trial.blue().zMeters(), actual.zMeters(), TOLERANCE, trial.label());
          assertMatrix(matrix(trial.blue()), actual, trial.label());
        });
  }

  @Test
  void redAllianceFrameStartsInTheOppositeCorner() {
    forAll(
        (trial, random) -> {
          TelemetryPose actual = trial.bridge().toRedAllianceFrame(trial.blue());
          assertEquals(
              trial.length() - trial.blue().xMeters(), actual.xMeters(), TOLERANCE, trial.label());
          assertEquals(
              trial.width() - trial.blue().yMeters(), actual.yMeters(), TOLERANCE, trial.label());
          assertEquals(trial.blue().zMeters(), actual.zMeters(), TOLERANCE, trial.label());
          assertMatrix(turned(matrix(trial.blue())), actual, trial.label());
        });
  }

  /** What one robot sees of another does not depend on where the field origin is. */
  @Test
  void relativePosesAreTheSameFromEveryOrigin() {
    forAll(
        (trial, random) -> {
          TelemetryPose reference = randomPose(random, trial.length(), trial.width());
          TelemetryPose expected = trial.blue().relativeTo(reference);

          double[][] rotation = matrix(reference);
          double dx = trial.blue().xMeters() - reference.xMeters();
          double dy = trial.blue().yMeters() - reference.yMeters();
          double dz = trial.blue().zMeters() - reference.zMeters();
          double[] seen = new double[3];
          for (int axis = 0; axis < 3; axis++) {
            seen[axis] = rotation[0][axis] * dx + rotation[1][axis] * dy + rotation[2][axis] * dz;
          }
          assertArrayEquals(
              seen,
              new double[] {expected.xMeters(), expected.yMeters(), expected.zMeters()},
              TOLERANCE,
              trial.label());
          assertMatrix(
              transposeTimes(rotation, matrix(trial.blue())), expected, trial.label() + " blue");

          AdvantageScopePoseBridge bridge = trial.bridge();
          assertSamePose(
              expected,
              bridge.toCenterRed(trial.blue()).relativeTo(bridge.toCenterRed(reference)),
              trial.label());
          assertSamePose(
              expected,
              bridge.toCenterOrigin(trial.blue()).relativeTo(bridge.toCenterOrigin(reference)),
              trial.label());
        });
  }

  @Test
  void theArrayListsThePositionThenTheQuaternionWithWFirst() {
    forAll(
        (trial, random) -> {
          TelemetryPose pose = trial.blue();
          assertArrayEquals(
              new double[] {
                pose.xMeters(),
                pose.yMeters(),
                pose.zMeters(),
                pose.qw(),
                pose.qx(),
                pose.qy(),
                pose.qz()
              },
              pose.toDoubleArray(),
              trial.label());
        });
  }

  private static double[][] transposeTimes(final double[][] left, final double[][] right) {
    double[][] out = new double[3][3];
    for (int row = 0; row < 3; row++) {
      for (int col = 0; col < 3; col++) {
        for (int k = 0; k < 3; k++) {
          out[row][col] += left[k][row] * right[k][col];
        }
      }
    }
    return out;
  }

  private static void assertSamePose(
      final TelemetryPose expected, final TelemetryPose actual, final String label) {
    assertEquals(expected.xMeters(), actual.xMeters(), TOLERANCE, label);
    assertEquals(expected.yMeters(), actual.yMeters(), TOLERANCE, label);
    assertEquals(expected.zMeters(), actual.zMeters(), TOLERANCE, label);
    assertMatrix(matrix(expected), actual, label);
  }
}
