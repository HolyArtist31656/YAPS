// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;

@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class MultiRobotArenaCollisionAndThroughputTest {

  @Test
  void opposingRobotsCollidePhysicallyWithoutTunnelingInMujoco() {
    Path nativeLib = NativeLibraryTestSupport.requireMujoco();
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .build();
    try (YapsWorld world = YapsWorld.createMultiRobot(cfg, nativeLib, 2)) {
      assertEquals(2, world.robotCount());
      world.setRobotPose(0, 4.0, 4.0, 0.25, 0.0, true);
      world.setRobotPose(1, 6.0, 4.0, 0.25, Math.PI, true);

      double minDist = Double.POSITIVE_INFINITY;
      int maxContacts = 0;
      for (int tick = 0; tick < 150; tick++) {
        world.setRobotHolonomicDriveTarget(0, 3.0, 0.0, 0.0);
        world.setRobotHolonomicDriveTarget(1, -3.0, 0.0, 0.0);
        YapsWorldSnapshot snap = world.stepRobotPeriod();
        maxContacts = Math.max(maxContacts, snap.activeContactCount());
        var p0 = world.robotPoseBlueOrigin(0);
        var p1 = world.robotPoseBlueOrigin(1);
        double dist = Math.hypot(p1.xMeters() - p0.xMeters(), p1.yMeters() - p0.yMeters());
        minDist = Math.min(minDist, dist);
      }
      assertTrue(maxContacts > 0, "Expected active MuJoCo contacts during collision");
      assertTrue(minDist >= 0.62, "Robots tunneled through 0.70m bumper box: minDist=" + minDist);
    }
  }

  @Test
  void sixRobotArenaSustainsMultiRealtimeThroughputAndWallContainment() {
    Path nativeLib = NativeLibraryTestSupport.requireMujoco();
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .build();
    try (YapsWorld world = YapsWorld.createMultiRobot(cfg, nativeLib, 6)) {
      assertEquals(6, world.robotCount());
      for (int i = 0; i < 6; i++) {
        world.setRobotHolonomicDriveTarget(i, i < 3 ? 2.5 : -2.5, (i % 3 - 1) * 0.8, 0.5);
      }
      for (int w = 0; w < 50; w++) {
        world.stepRobotPeriod();
      }
      long startNs = System.nanoTime();
      for (int tick = 0; tick < 500; tick++) {
        world.stepRobotPeriod();
      }
      double wallSeconds = (System.nanoTime() - startNs) * 1e-9;
      double realtimeFactor = 10.0 / wallSeconds;
      assertTrue(
          realtimeFactor >= 4.0,
          String.format("6-robot arena throughput %.1fx RT below 4x RT CI floor", realtimeFactor));
      for (int i = 0; i < 6; i++) {
        var p = world.robotPoseBlueOrigin(i);
        assertTrue(p.xMeters() >= 0.0 && p.xMeters() <= 17.0, "Robot " + i + " escaped X walls");
        assertTrue(p.yMeters() >= 0.0 && p.yMeters() <= 9.0, "Robot " + i + " escaped Y walls");
      }
    }
  }
}
