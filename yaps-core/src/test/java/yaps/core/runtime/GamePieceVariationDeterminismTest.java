// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Verifies that game piece variation is seeded, bounded and off by default. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class GamePieceVariationDeterminismTest {

  private static final int BALLS = 24;
  private static final GamePieceVariationSpec REBUILT =
      GamePieceVariationSpec.rebuiltProductionAndAging();

  private static RobotSimulationConfig.Builder seeded(final long seed) {
    return RobotSimulationConfig.builder().withDeterministicSeed(seed);
  }

  /** Launches identical shots into each other and returns every ball pose of every tick. */
  private static List<TelemetryPose> simulate(final RobotSimulationConfig config) {
    try (YapsWorld world =
        YapsWorld.createArena(
            config,
            NativeLibraryTestSupport.requireMujoco(),
            1,
            BALLS,
            ArenaTestScenes.RADIUS,
            ArenaTestScenes.MASS,
            List.of())) {
      for (int i = 0; i < BALLS; i++) {
        double side = i % 2 == 0 ? 1.0 : -1.0;
        world.launchGamePiece(
            i,
            9.0 - side,
            0.8 + 0.25 * Math.floorDiv(i, 2),
            0.6,
            3.0 * side,
            0.0,
            1.0,
            0.0,
            -20.0,
            0.0);
      }
      List<TelemetryPose> poses = new ArrayList<>();
      for (int tick = 0; tick < 50; tick++) {
        world.stepRobotPeriod();
        poses.addAll(world.activeGamePiecePosesBlueOrigin());
      }
      return poses;
    }
  }

  // Record equality compares doubles bit for bit, so there is no tolerance in these tests.
  @Test
  void noVariationIsTheDefaultAndIgnoresTheSeed() {
    List<TelemetryPose> baseline = simulate(seeded(1L).build());
    assertEquals(
        baseline,
        simulate(seeded(1L).withGamePieceVariation(GamePieceVariationSpec.none()).build()));
    assertEquals(baseline, simulate(seeded(2L).build()));
    assertEquals(
        ArenaTestScenes.mjcf(BALLS, null, GamePieceVariationSpec.none(), 1L),
        ArenaTestScenes.mjcf(BALLS, null, GamePieceVariationSpec.none(), 2L));
  }

  @Test
  void sameSeedRepeatsAndOtherSeedsSpreadWithinBounds() {
    List<TelemetryPose> first = simulate(seeded(1L).withGamePieceVariation(REBUILT).build());
    assertEquals(first, simulate(seeded(1L).withGamePieceVariation(REBUILT).build()));

    List<TelemetryPose> other = simulate(seeded(2L).withGamePieceVariation(REBUILT).build());
    assertNotEquals(first, other);
    // Compare after 0.2 s, when the balls are still in free flight or in their first collision.
    double largest = 0.0;
    for (int i = 9 * BALLS; i < 10 * BALLS; i++) {
      largest = Math.max(largest, Math.abs(first.get(i).xMeters() - other.get(i).xMeters()));
    }
    assertTrue(largest > 1.0e-5 && largest < 0.05, "spread after 0.2 s: " + largest);
  }

  @Test
  void samplesCoverTheRebuiltRangeAndStayInsideIt() {
    List<GamePieceVariationSpec.Sample> samples = REBUILT.sample(504, 7L);
    double minMass = Double.POSITIVE_INFINITY;
    double maxMass = 0.0;
    double minStiffness = Double.POSITIVE_INFINITY;
    double maxStiffness = 0.0;
    for (GamePieceVariationSpec.Sample sample : samples) {
      double mass = ArenaTestScenes.MASS * sample.massScale();
      minMass = Math.min(minMass, mass);
      maxMass = Math.max(maxMass, mass);
      minStiffness = Math.min(minStiffness, sample.stiffnessScale());
      maxStiffness = Math.max(maxStiffness, sample.stiffnessScale());
    }
    assertTrue(minMass >= 0.203 - 1e-12 && minMass < 0.204, "lightest ball " + minMass);
    assertTrue(maxMass <= 0.227 + 1e-12 && maxMass > 0.226, "heaviest ball " + maxMass);
    assertTrue(minStiffness >= 1.0 && minStiffness < 1.005, "softest ball " + minStiffness);
    assertTrue(maxStiffness <= 1.1 + 1e-12 && maxStiffness > 1.095, "stiffest " + maxStiffness);
    assertEquals(samples.subList(0, 100), REBUILT.sample(100, 7L));
    assertNotEquals(samples, REBUILT.sample(504, 8L));
  }

  @Test
  void variedBallTouchesTheCarpetOnce() {
    int[] contacts = new int[2];
    GamePieceVariationSpec[] specs = {GamePieceVariationSpec.none(), REBUILT};
    for (int i = 0; i < 2; i++) {
      try (NativePhysicsBridge bridge =
          ArenaTestScenes.open(ArenaTestScenes.mjcf(1, null, specs[i], 3L))) {
        bridge.setBodyPose(1, 8.0, 1.0, ArenaTestScenes.RADIUS, 1.0, 0.0, 0.0, 0.0, true);
        bridge.step(1.0);
        contacts[i] = bridge.activeContactCount();
      }
    }
    assertEquals(contacts[0], contacts[1], "the explicit pair must replace the default contact");
  }

  @Test
  void invalidRangesAreRejected() {
    assertTrue(GamePieceVariationSpec.none().isNone());
    assertThrows(
        IllegalArgumentException.class, () -> new GamePieceVariationSpec(0.0, 1.0, 1.0, 1.0));
    assertThrows(
        IllegalArgumentException.class, () -> new GamePieceVariationSpec(1.1, 1.0, 1.0, 1.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new GamePieceVariationSpec(1.0, 1.0, 1.0, Double.POSITIVE_INFINITY));
    assertThrows(
        IllegalArgumentException.class,
        () -> new GamePieceVariationSpec(1.0, 1.0, Double.NaN, 1.0));
  }
}
