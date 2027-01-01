// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.exceptions.RobotSimConfigurationException;

/** Physical validity of the rigid-body inertia of the built-in robot, and of its mass input. */
@SuppressWarnings("deprecation") // RobotSimulationConfig is still the engine's own format.
final class YapsInertiaTensorValidityTest {

  private static final double TOLERANCE = 1e-12;

  @ParameterizedTest
  @CsvSource({
    "1.0, false", "25.0, false", "56.0, false", "68.0, false",
    "1.0, true", "25.0, true", "56.0, true", "68.0, true"
  })
  void inertiaTensorIsSymmetric(final double massKilograms, final boolean wheeled) {
    double[][] tensor = tensor(massKilograms, wheeled);

    for (int row = 0; row < 3; row++) {
      for (int column = row + 1; column < 3; column++) {
        assertEquals(tensor[row][column], tensor[column][row], TOLERANCE);
      }
    }
  }

  @ParameterizedTest
  @CsvSource({
    "1.0, false", "25.0, false", "56.0, false", "68.0, false",
    "1.0, true", "25.0, true", "56.0, true", "68.0, true"
  })
  void inertiaTensorIsPositiveDefinite(final double massKilograms, final boolean wheeled) {
    double[][] t = tensor(massKilograms, wheeled);

    // Sylvester's criterion: every leading principal minor of a symmetric matrix is positive.
    double first = t[0][0];
    double second = t[0][0] * t[1][1] - t[0][1] * t[1][0];
    double third =
        t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1])
            - t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0])
            + t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0]);

    assertTrue(Double.isFinite(third), "determinant must be finite");
    assertTrue(first > 0.0, "first minor " + first);
    assertTrue(second > 0.0, "second minor " + second);
    assertTrue(third > 0.0, "determinant " + third);
  }

  @ParameterizedTest
  @CsvSource({
    "1.0, false", "25.0, false", "56.0, false", "68.0, false",
    "1.0, true", "25.0, true", "56.0, true", "68.0, true"
  })
  void principalMomentsSatisfyTriangleInequality(
      final double massKilograms, final boolean wheeled) {
    double[][] tensor = tensor(massKilograms, wheeled);
    double ixx = tensor[0][0];
    double iyy = tensor[1][1];
    double izz = tensor[2][2];

    assertTrue(ixx + iyy >= izz, "Ixx + Iyy >= Izz");
    assertTrue(iyy + izz >= ixx, "Iyy + Izz >= Ixx");
    assertTrue(izz + ixx >= iyy, "Izz + Ixx >= Iyy");
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {
        0.0,
        -0.0,
        -1.0,
        -56.0,
        Double.NaN,
        Double.POSITIVE_INFINITY,
        Double.NEGATIVE_INFINITY
      })
  void robotSimConfigRejectsInvalidMassAndKeepsThePreviousOne(final double massKilograms) {
    RobotSimConfig config = new RobotSimConfig().withMass(Kilograms.of(50.0));

    assertThrows(
        RobotSimConfigurationException.class, () -> config.withMass(Kilograms.of(massKilograms)));
    assertEquals(50.0, config.getMass().in(Kilograms), TOLERANCE);
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {
        0.0,
        -0.0,
        -1.0,
        -56.0,
        Double.NaN,
        Double.POSITIVE_INFINITY,
        Double.NEGATIVE_INFINITY
      })
  void immutableConfigBuilderRejectsInvalidMass(final double massKilograms) {
    RobotSimulationConfig.Builder builder =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, massKilograms, 0.60);

    assertThrows(IllegalArgumentException.class, builder::build);
  }

  /** Expands the {roll and pitch, yaw} moments into the full body-frame tensor. */
  private static double[][] tensor(final double massKilograms, final boolean wheeled) {
    double[] inertia = ArenaMjcf.robotInertia(massKilograms, wheeled);
    return new double[][] {
      {inertia[0], 0.0, 0.0},
      {0.0, inertia[0], 0.0},
      {0.0, 0.0, inertia[1]}
    };
  }
}
