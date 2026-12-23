// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Compressed match with six robots and all 504 FUEL balls: ramming, reversals, Bump crossings, wall
 * hits and fast shots. A diverged solver makes {@code stepRobotPeriod} throw.
 */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class ArenaFullMatchStabilityTest {

  private static final int ROBOTS = 6;
  private static final int BALLS = 504;
  private static final int TICKS = 250;
  private static final double FIELD_LENGTH = 16.54;
  private static final double FIELD_WIDTH = 8.07;

  /** Lowest wall height. A ball that leaves below it went through a wall, not over it. */
  private static final double SIDE_WALL_HEIGHT = 0.51;

  @Test
  void sixRobotsAndAllFuelStayUprightContainedAndPowered() {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(2026L)
            .build();
    SplittableRandom random = new SplittableRandom(2026L);
    try (YapsWorld world =
        YapsWorld.createArena(
            config,
            NativeLibraryTestSupport.requireMujoco(),
            ROBOTS,
            BALLS,
            ArenaTestScenes.RADIUS,
            ArenaTestScenes.MASS,
            List.of(),
            ArenaTestScenes.rebuiltField())) {
      placeFuel(world, random);
      double minVolts = Double.POSITIVE_INFINITY;
      double peakCelsius = 0.0;
      double maxFlex = 0.0;
      double minUp = 1.0;
      int escaped = 0;
      for (int tick = 0; tick < TICKS; tick++) {
        if (tick % 40 == 0) {
          driveToRandomPoints(world, random);
        }
        if (tick % 5 == 2) {
          shoot(world, random, tick / 5);
        }
        YapsWorldSnapshot snapshot = world.stepRobotPeriod();
        minVolts = Math.min(minVolts, snapshot.batteryVoltageVolts());
        peakCelsius = Math.max(peakCelsius, snapshot.peakMotorWindingTempCelsius());
        maxFlex = Math.max(maxFlex, world.maxPerimeterFlexMeters());
        for (int robot = 0; robot < ROBOTS; robot++) {
          TelemetryPose pose = world.robotPoseBlueOrigin(robot);
          minUp = Math.min(minUp, 1.0 - 2.0 * (pose.qx() * pose.qx() + pose.qy() * pose.qy()));
        }
        escaped += countAndParkEscapedFuel(world);
      }
      assertTrue(minUp > 0.5, "A robot tipped over, minUp=" + minUp);
      assertEquals(0, escaped, "FUEL went through a wall or the carpet");
      assertTrue(maxFlex <= 0.035, "maxFlex=" + maxFlex);
      assertTrue(maxFlex > 0.001, "The match should hit a wall, maxFlex=" + maxFlex);
      assertTrue(minVolts > 7.2, "minVolts=" + minVolts);
      assertTrue(peakCelsius < 95.0, "peakCelsius=" + peakCelsius);
      assertEquals(0, world.bufferFullWarnings());
    }
  }

  private static void placeFuel(final YapsWorld world, final SplittableRandom random) {
    for (int i = 0; i < BALLS; i++) {
      int layer = i / 126;
      int column = i % 126 / 14;
      int row = i % 14;
      world.setGamePiecePose(
          i,
          7.55 + 0.18 * column + 0.02 * random.nextDouble(),
          2.85 + 0.18 * row + 0.02 * random.nextDouble(),
          0.09 + 0.17 * layer,
          true);
    }
  }

  private static void driveToRandomPoints(final YapsWorld world, final SplittableRandom random) {
    for (int robot = 0; robot < ROBOTS; robot++) {
      TelemetryPose pose = world.robotPoseBlueOrigin(robot);
      double dx = random.nextDouble(0.2, FIELD_LENGTH - 0.2) - pose.xMeters();
      double dy = random.nextDouble(0.2, FIELD_WIDTH - 0.2) - pose.yMeters();
      double scale = 3.8 / Math.max(0.1, Math.hypot(dx, dy));
      world.setRobotHolonomicDriveTarget(
          robot, dx * scale, dy * scale, robot % 2 == 0 ? 1.5 : -1.5);
    }
  }

  /** Fires a ball at 12 m/s in a random direction from above the robots. */
  private static void shoot(final YapsWorld world, final SplittableRandom random, final int ball) {
    double heading = random.nextDouble(2.0 * Math.PI);
    world.launchGamePiece(
        ball,
        random.nextDouble(6.5, 10.0),
        random.nextDouble(2.0, 6.0),
        1.0,
        12.0 * Math.cos(heading),
        12.0 * Math.sin(heading),
        0.0);
  }

  /** Counts balls that passed through a wall or the carpet. Balls over the top are only parked. */
  private static int countAndParkEscapedFuel(final YapsWorld world) {
    int escaped = 0;
    for (int i = 0; i < BALLS; i++) {
      if (!world.isGamePieceActive(i)) {
        continue;
      }
      TelemetryPose ball = world.gamePiecePoseBlueOrigin(i);
      boolean outside =
          ball.xMeters() < 0.0
              || ball.xMeters() > FIELD_LENGTH
              || ball.yMeters() < 0.0
              || ball.yMeters() > FIELD_WIDTH;
      if (ball.zMeters() < 0.0 || (outside && ball.zMeters() < SIDE_WALL_HEIGHT)) {
        escaped++;
      }
      if (outside) {
        world.parkGamePiece(i);
      }
    }
    return escaped;
  }
}
