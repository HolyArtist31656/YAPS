// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.SplittableRandom;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Measures FUEL bounce, rolling resistance and pile stability in live MuJoCo. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class GamePieceBounceAndRollingResistanceTest {

  private static final int BALL = ArenaTestScenes.FIRST_BALL;
  private static final double RADIUS = ArenaTestScenes.RADIUS;

  private static NativePhysicsBridge open(
      final int balls,
      final @Nullable ArenaFieldSpec field,
      final GamePieceVariationSpec variation) {
    return ArenaTestScenes.open(ArenaTestScenes.mjcf(balls, field, variation, 5L));
  }

  /** Drops a ball and returns sqrt(rebound height / drop height). */
  private static double carpetRestitution(
      final NativePhysicsBridge bridge, final double dropMeters) {
    bridge.setBodyPose(BALL, 8.0, 1.0, RADIUS + dropMeters, 1.0, 0.0, 0.0, 0.0, true);
    boolean rebounding = false;
    double peak = 0.0;
    for (int step = 0; step < 1000; step++) {
      bridge.step(ArenaTestScenes.STEP_SECONDS);
      RigidBodySnapshot ball = bridge.readBodySnapshot(BALL);
      rebounding |= ball.linearVelocityZMps() > 0.0;
      if (rebounding) {
        peak = Math.max(peak, ball.positionZMeters() - RADIUS);
        if (ball.linearVelocityZMps() < 0.0) {
          break;
        }
      }
    }
    return Math.sqrt(peak / dropMeters);
  }

  /**
   * The timestep catches an impact at a different phase for each height, so test a range.
   *
   * @param tolerance allowed deviation of any single drop
   */
  private static void assertCarpetRestitution(
      final NativePhysicsBridge bridge, final double tolerance) {
    double sum = 0.0;
    for (int i = -20; i <= 20; i++) {
      double drop = 1.0 + 0.01 * i;
      double restitution = carpetRestitution(bridge, drop);
      assertEquals(0.65, restitution, tolerance, "drop height " + drop);
      sum += restitution;
    }
    assertEquals(0.65, sum / 41.0, 0.02, "mean carpet restitution");
  }

  @Test
  void fuelDroppedOnCarpetReboundsLikeTheDropTest() {
    for (ArenaFieldSpec field : new ArenaFieldSpec[] {null, ArenaTestScenes.rebuiltField()}) {
      try (NativePhysicsBridge bridge = open(1, field, GamePieceVariationSpec.none())) {
        assertCarpetRestitution(bridge, 0.05);
      }
    }
  }

  @Test
  void stiffnessVariationKeepsTheCarpetBounce() {
    try (NativePhysicsBridge bridge =
        open(1, null, new GamePieceVariationSpec(1.0, 1.0, 1.1, 1.1))) {
      // A stiffer ball has a shorter contact, so one drop scatters more (0.626 to 0.708).
      assertCarpetRestitution(bridge, 0.07);
    }
  }

  @Test
  void collidingFuelBallsRestituteHalfTheirClosingSpeed() {
    double sum = 0.0;
    int count = 0;
    try (NativePhysicsBridge bridge = open(2, null, GamePieceVariationSpec.none())) {
      for (double closing = 2.0; closing <= 8.01; closing += 0.25) {
        bridge.setBodyPose(BALL, 7.9, 1.0, 3.0, 1.0, 0.0, 0.0, 0.0, true);
        bridge.setBodyPose(BALL + 1, 8.1, 1.0, 3.0, 1.0, 0.0, 0.0, 0.0, true);
        bridge.setBodyVelocity(BALL, 0.5 * closing, 0.0, 0.0, 0.0, 0.0, 0.0);
        bridge.setBodyVelocity(BALL + 1, -0.5 * closing, 0.0, 0.0, 0.0, 0.0, 0.0);
        double separating = 0.0;
        for (int step = 0; step < 60; step++) {
          bridge.step(ArenaTestScenes.STEP_SECONDS);
          separating =
              Math.max(
                  separating,
                  bridge.readBodySnapshot(BALL + 1).linearVelocityXMps()
                      - bridge.readBodySnapshot(BALL).linearVelocityXMps());
        }
        assertEquals(0.50, separating / closing, 0.05, "closing speed " + closing);
        sum += separating / closing;
        count++;
      }
    }
    assertEquals(0.50, sum / count, 0.02, "mean ball-on-ball restitution");
  }

  @Test
  void rollingFuelSlowsDownOnCarpetInBothArenas() {
    for (ArenaFieldSpec field : new ArenaFieldSpec[] {null, ArenaTestScenes.rebuiltField()}) {
      try (NativePhysicsBridge bridge = open(1, field, GamePieceVariationSpec.none())) {
        bridge.setBodyPose(BALL, 7.0, 1.0, RADIUS, 1.0, 0.0, 0.0, 0.0, true);
        bridge.step(0.4);
        // Rolling without slipping, so sliding friction has nothing to remove.
        bridge.setBodyVelocity(BALL, 2.0, 0.0, 0.0, 0.0, 2.0 / RADIUS, 0.0);
        bridge.step(0.1);
        double before = bridge.readBodySnapshot(BALL).linearVelocityXMps();
        bridge.step(0.6);
        double after = bridge.readBodySnapshot(BALL).linearVelocityXMps();
        assertEquals(0.95, (before - after) / 0.6, 0.15, "rolling deceleration in m/s^2");
      }
    }
  }

  /** A diverged solver makes {@code stepRobotPeriod} throw, so finishing also proves BADQ* == 0. */
  @Test
  void fullFieldPileSettlesAndSurvivesSixRobots() {
    int balls = 504;
    RobotSimulationConfig config =
        RobotSimulationConfig.builder().withDriveCurrentLimits(60.0, 40.0).build();
    try (YapsWorld world =
        YapsWorld.createArena(
            config,
            NativeLibraryTestSupport.requireMujoco(),
            6,
            balls,
            RADIUS,
            ArenaTestScenes.MASS,
            List.of(),
            ArenaTestScenes.rebuiltField())) {
      // Uneven columns topple into a real pile, which is much harder to solve than neat stacks.
      SplittableRandom random = new SplittableRandom(2L);
      double top = 0.0;
      for (int i = 0; i < balls; i++) {
        double z = 0.09 + 0.17 * Math.floorDiv(i, 126);
        top = Math.max(top, z);
        world.setGamePiecePose(
            i,
            7.55 + 0.18 * (i % 9) + 0.02 * random.nextDouble(),
            2.85 + 0.18 * (Math.floorDiv(i, 9) % 14) + 0.02 * random.nextDouble(),
            z,
            true);
      }
      double meanSpeed = 0.0;
      List<TelemetryPose> previous = world.activeGamePiecePosesBlueOrigin();
      for (int tick = 0; tick < 200; tick++) {
        world.stepRobotPeriod();
        List<TelemetryPose> now = world.activeGamePiecePosesBlueOrigin();
        meanSpeed = 0.0;
        for (int i = 0; i < balls; i++) {
          TelemetryPose a = previous.get(i);
          TelemetryPose b = now.get(i);
          double planar = Math.hypot(b.xMeters() - a.xMeters(), b.yMeters() - a.yMeters());
          meanSpeed += Math.hypot(planar, b.zMeters() - a.zMeters()) / 0.02 / balls;
          assertTrue(b.zMeters() < top + 0.10, "pile must not eject ball " + i);
        }
        previous = now;
      }
      assertTrue(meanSpeed < 0.05, "pile must come to rest, mean speed " + meanSpeed);
      assertEquals(0, world.bufferFullWarnings());

      for (int robot = 0; robot < 6; robot++) {
        world.setRobotHolonomicDriveTarget(robot, robot < 3 ? 3.0 : -3.0, 0.0, 0.5);
      }
      double minVolts = Double.POSITIVE_INFINITY;
      for (int tick = 0; tick < 100; tick++) {
        minVolts = Math.min(minVolts, world.stepRobotPeriod().batteryVoltageVolts());
        for (TelemetryPose robot : world.allRobotPosesBlueOrigin()) {
          double up = 1.0 - 2.0 * (robot.qx() * robot.qx() + robot.qy() * robot.qy());
          assertTrue(up > 0.5, "robot tipped over");
        }
      }
      assertTrue(minVolts > 7.2, "minimum battery voltage " + minVolts);
      assertEquals(0, world.bufferFullWarnings());
      for (TelemetryPose ball : world.activeGamePiecePosesBlueOrigin()) {
        assertTrue(ball.zMeters() > 0.0, "ball below the carpet");
      }
    }
  }
}
