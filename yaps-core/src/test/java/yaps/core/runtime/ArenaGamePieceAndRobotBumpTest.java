// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;

@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class ArenaGamePieceAndRobotBumpTest {
  @Test
  void sixRobotsAndFieldFuelSimulateLaunchBumpAndParkInMujoco() {
    String lib = System.getProperty("yaps.native.library", "");
    Assumptions.assumeTrue(!lib.isBlank() && Files.exists(Path.of(lib)));
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(42L)
            .build();
    var obs = List.of(new YapsWorld.ArenaObstacle(4.0, 3.4, 5.2, 4.6, 1.85));
    try (YapsWorld w = YapsWorld.createArena(cfg, Path.of(lib), 6, 120, 0.075, 0.2155, obs)) {
      w.setRobotPose(0, 2.0, 2.0, 0.15, 0.0, true);
      w.setGamePiecePose(0, 2.55, 2.0, 0.08, true);
      w.launchGamePiece(1, 2.0, 6.0, 0.60, 4.0, 0.0, 3.0);
      assertEquals(2, w.activeGamePiecePosesBlueOrigin().size());
      w.setRobotHolonomicDriveTarget(0, 3.0, 0.0, 0.0);
      long t0 = System.nanoTime();
      for (int k = 0; k < 25; k++) w.stepRobotPeriod();
      double wallSec = (System.nanoTime() - t0) * 1e-9;
      assertTrue(w.gamePiecePoseBlueOrigin(0).xMeters() > 2.65, "robot should bump floor fuel");
      assertTrue(w.gamePiecePoseBlueOrigin(1).xMeters() > 3.2, "launched fuel should fly forward");
      assertTrue(w.gamePiecePoseBlueOrigin(1).zMeters() >= 0.05, "launched fuel stays above floor");
      w.parkGamePiece(0);
      assertEquals(1, w.activeGamePiecePosesBlueOrigin().size());
      assertTrue(wallSec < 5.0);
    }
  }
}
