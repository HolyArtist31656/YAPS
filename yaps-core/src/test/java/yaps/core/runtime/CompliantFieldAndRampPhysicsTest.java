// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.sensors.BodyFrameImuPreset;

@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class CompliantFieldAndRampPhysicsTest {
  @Test
  void robotClimbsBumpRampAndFunnelCapturesDroppedBallInMujoco() {
    String lib = System.getProperty("yaps.native.library", "");
    Assumptions.assumeTrue(!lib.isBlank() && Files.exists(Path.of(lib)));
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(7L)
            .build();
    ArenaFieldSpec spec = ArenaFieldSpec.rebuilt2026Default(16.54, 8.07);
    try (YapsWorld w =
        YapsWorld.createArena(cfg, Path.of(lib), 1, 8, 0.075, 0.2155, List.of(), spec)) {
      w.setRobotPose(0, 3.60, 2.38, 0.16, 0.0, true);
      w.setRobotHolonomicDriveTarget(0, 2.6, 0.0, 0.0);
      w.launchGamePiece(0, 4.92, 4.035, 2.10, -0.35, 0.0, -0.5);
      double maxZ = 0.0;
      List<String> captured = new ArrayList<>();
      for (int k = 0; k < 60; k++) {
        w.stepRobotPeriod();
        maxZ = Math.max(maxZ, w.robotPoseBlueOrigin(0).zMeters());
        w.pollFunnelCaptures(spec.funnels(), captured);
      }
      assertTrue(maxZ > 0.23, "robot should climb Bump ramp, maxZ=" + maxZ);
      assertTrue(captured.contains("BLUE"), "Blue Hub funnel should capture dropped ball");
    }
  }
}
