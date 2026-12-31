// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;

/** Checks that {@link SimWorld} uses the right conversion for each {@link FieldOrigin}. */
final class SimWorldFieldOriginPropertyTest {

  private static final long SEED = 0x59415053_0F0L;
  private static final int TRIALS = 200;
  private static final double TOLERANCE = 1.0e-9;

  /** Size of the field pack "rebuilt". */
  private static final double LENGTH = 16.54048;

  private static final double WIDTH = 8.06958;

  private static double wrapped(final double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }

  private static void assertPosition(
      final double expectedX, final double expectedY, final Pose3d actual, final String label) {
    assertEquals(expectedX, actual.getX(), TOLERANCE, label + " x");
    assertEquals(expectedY, actual.getY(), TOLERANCE, label + " y");
  }

  @Test
  void robotsAndGamePiecesUseTheRequestedOrigin() {
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig())
            .withFieldOrigin(FieldOrigin.BLUE)
            .withHeadless(true)
            .withSeasonField("rebuilt")
            .withGamePieceCount(1);
    SplittableRandom random = new SplittableRandom(SEED);
    try (SimWorld world = new SimWorld(config)) {
      for (int i = 0; i < TRIALS; i++) {
        double x = random.nextDouble(1.0, LENGTH - 1.0);
        double y = random.nextDouble(1.0, WIDTH - 1.0);
        double yaw = random.nextDouble(-Math.PI, Math.PI);
        String label = "trial " + i + " (" + x + ", " + y + ", " + yaw + ")";
        world.setSimPose(new Pose2d(x, y, Rotation2d.fromRadians(yaw)));
        world.getGamePieces().place(0, new Translation3d(x, y, 0.5));

        for (FieldOrigin origin : FieldOrigin.values()) {
          double expectedX =
              switch (origin) {
                case BLUE -> x;
                case CENTER -> x - 0.5 * LENGTH;
                case CENTER_RED -> 0.5 * LENGTH - x;
              };
          double expectedY =
              switch (origin) {
                case BLUE -> y;
                case CENTER -> y - 0.5 * WIDTH;
                case CENTER_RED -> 0.5 * WIDTH - y;
              };
          double turn = origin == FieldOrigin.CENTER_RED ? Math.PI : 0.0;
          List<Pose3d> robots = world.getRobotPoses(origin);
          assertEquals(1, robots.size(), label);
          Pose3d robot = robots.getFirst();
          assertPosition(expectedX, expectedY, robot, label + " robot " + origin);
          assertEquals(
              0.0, wrapped(robot.getRotation().getZ() - yaw - turn), TOLERANCE, label + " yaw");

          Pose3d piece = world.getGamePieces().getPoses(origin).getFirst();
          assertPosition(expectedX, expectedY, piece, label + " piece " + origin);
          assertEquals(0.5, piece.getZ(), TOLERANCE, label);
        }
      }
    }
  }
}
