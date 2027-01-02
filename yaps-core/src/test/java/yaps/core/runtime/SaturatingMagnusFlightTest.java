// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.Test;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Compares high-spin flight in MuJoCo with the analytical model, and checks what is switched off.
 */
@SuppressWarnings("deprecation") // Drives the engine that SimWorld wraps.
final class SaturatingMagnusFlightTest {

  private static final double START_X = 1.0;
  private static final double START_Y = 1.0;
  private static final double START_Z = 2.0;

  /** Indices in MuJoCo's geom_fluid. */
  private static final int MAGNUS = 5;

  private static final int ADDED_MASS = 6;

  /** Highest point above the start, range and sideways offset at the start height. */
  private record Flight(double apex, double range, double sideways) {}

  private static YapsWorld open(final AerodynamicsMode mode) {
    return YapsWorld.open(
        NativeLibraryTestSupport.requireMujoco(),
        new SimWorldConfig(new RobotSimConfig())
            .withGamePieceCount(2)
            .withAerodynamics(mode)
            .toWorldSetup());
  }

  private static double[] shot(final double speed, final double degrees) {
    double angle = Math.toRadians(degrees);
    return new double[] {speed * Math.cos(angle), speed * Math.sin(angle)};
  }

  private static Flight fly(
      final YapsWorld world,
      final double speed,
      final double degrees,
      final double wy,
      final double wz) {
    double[] v = shot(speed, degrees);
    world.launchGamePiece(0, START_X, START_Y, START_Z, v[0], 0.0, v[1], 0.0, wy, wz);
    double[] z = {START_Z, START_Z, START_Z};
    double apex = START_Z;
    TelemetryPose last = world.gamePiecePoseBlueOrigin(0);
    for (int tick = 0; tick < 300; tick++) {
      world.stepRobotPeriod();
      TelemetryPose now = world.gamePiecePoseBlueOrigin(0);
      z = new double[] {z[1], z[2], now.zMeters()};
      if (tick > 0 && z[1] >= z[0] && z[1] >= z[2]) {
        // Vertex of the parabola through three ticks.
        double slope = 0.5 * (z[2] - z[0]);
        apex = z[1] - slope * slope / (2.0 * (z[0] - 2.0 * z[1] + z[2]));
      }
      if (now.zMeters() <= START_Z) {
        double f = (last.zMeters() - START_Z) / (last.zMeters() - now.zMeters());
        return new Flight(
            apex - START_Z,
            last.xMeters() + f * (now.xMeters() - last.xMeters()) - START_X,
            last.yMeters() + f * (now.yMeters() - last.yMeters()) - START_Y);
      }
      last = now;
    }
    throw new AssertionError("ball never came down");
  }

  private static Flight model(final double speed, final double degrees, final double wy) {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
    double[] v = shot(speed, degrees);
    ProjectileFlightState state =
        new ProjectileFlightState(
            AerodynamicVector.ZERO,
            new AerodynamicVector(v[0], 0.0, v[1]),
            new AerodynamicVector(0.0, wy, 0.0));
    double apex = 0.0;
    while (true) {
      ProjectileFlightState next = model.stepRk4(state, 0.001);
      AerodynamicVector now = next.positionMeters();
      apex = Math.max(apex, now.z());
      if (now.z() <= 0.0) {
        AerodynamicVector last = state.positionMeters();
        return new Flight(
            apex, last.x() + last.z() / (last.z() - now.z()) * (now.x() - last.x()), 0.0);
      }
      state = next;
    }
  }

  @Test
  void onlyTheBuiltInMagnusAndAddedMassAreSwitchedOff() {
    try (YapsWorld linear = open(AerodynamicsMode.LINEAR_MAGNUS);
        YapsWorld saturating = open(AerodynamicsMode.SATURATING_NATHAN)) {
      for (int piece = 0; piece < 2; piece++) {
        double[] before = linear.gamePieceFluidCoefficients(piece);
        double[] after = saturating.gamePieceFluidCoefficients(piece);
        assertEquals(0.80, before[MAGNUS], 0.0);
        assertTrue(before[ADDED_MASS] > 0.0);
        assertEquals(0.0, after[MAGNUS], 0.0);
        assertArrayEquals(new double[3], Arrays.copyOfRange(after, ADDED_MASS, ADDED_MASS + 3));
        assertArrayEquals(Arrays.copyOf(before, MAGNUS), Arrays.copyOf(after, MAGNUS));
      }
    }
  }

  @Test
  void flightMatchesTheModelWithinOnePercentUpTo350RadPerSec() {
    try (YapsWorld world = open(AerodynamicsMode.SATURATING_NATHAN)) {
      for (double[] shot : new double[][] {{8.0, 60.0}, {10.0, 30.0}, {10.0, 45.0}, {12.0, 45.0}}) {
        for (double spin : new double[] {0.0, 40.0, 75.0, 150.0, 250.0, 350.0}) {
          Flight expected = model(shot[0], shot[1], -spin);
          Flight actual = fly(world, shot[0], shot[1], -spin, 0.0);
          String name = Arrays.toString(shot) + ", backspin " + spin + ": " + actual;
          assertEquals(expected.range(), actual.range(), 0.01 * expected.range(), name);
          assertEquals(expected.apex(), actual.apex(), 0.01 * expected.apex(), name);
        }
      }
    }
  }

  @Test
  void moreBackspinRaisesApexAndRangeOfAFlatShotLessAndLess() {
    try (YapsWorld world = open(AerodynamicsMode.SATURATING_NATHAN)) {
      Flight previous = fly(world, 10.0, 30.0, 0.0, 0.0);
      Flight previousGain = new Flight(Double.MAX_VALUE, Double.MAX_VALUE, 0.0);
      for (int spin = 50; spin <= 350; spin += 50) {
        Flight now = fly(world, 10.0, 30.0, -spin, 0.0);
        Flight gain = new Flight(now.apex() - previous.apex(), now.range() - previous.range(), 0.0);
        String name = spin + " rad/s adds " + gain;
        assertTrue(gain.apex() > 0.0 && gain.apex() < previousGain.apex(), name);
        assertTrue(gain.range() > 0.0 && gain.range() < previousGain.range(), name);
        previous = now;
        previousGain = gain;
      }
    }
  }

  @Test
  void theLinearLiftOvershootsAtHighSpin() {
    try (YapsWorld world = open(AerodynamicsMode.LINEAR_MAGNUS)) {
      double apex = fly(world, 10.0, 45.0, -300.0, 0.0).apex();
      assertTrue(apex > 1.2 * model(10.0, 45.0, -300.0).apex(), "apex " + apex);
    }
  }

  @Test
  void spinBendsTheFlightInItsDirection() {
    try (YapsWorld saturating = open(AerodynamicsMode.SATURATING_NATHAN)) {
      Flight straight = fly(saturating, 10.0, 30.0, 0.0, 0.0);
      assertEquals(0.0, straight.sideways(), 1e-12);
      assertTrue(fly(saturating, 10.0, 30.0, 200.0, 0.0).range() < straight.range() - 0.5);
      // Lift acts along spin x velocity: +Z spin on a +X shot pushes the ball toward +Y.
      double left = fly(saturating, 10.0, 30.0, 0.0, 200.0).sideways();
      double right = fly(saturating, 10.0, 30.0, 0.0, -200.0).sideways();
      assertTrue(left > 0.5, "sideways " + left);
      assertEquals(-left, right, 1e-9);
    }
  }

  @Test
  @SuppressWarnings("NullAway") // Passes null on purpose.
  void configKeepsTheModeAndRefusesNull() {
    SimWorldConfig config = new SimWorldConfig(new RobotSimConfig());
    assertEquals(AerodynamicsMode.LINEAR_MAGNUS, config.getAerodynamics());
    config.withAerodynamics(AerodynamicsMode.SATURATING_NATHAN);
    assertEquals(AerodynamicsMode.SATURATING_NATHAN, config.getAerodynamics());
    assertThrows(RobotSimConfigurationException.class, () -> config.withAerodynamics(null));
  }
}
