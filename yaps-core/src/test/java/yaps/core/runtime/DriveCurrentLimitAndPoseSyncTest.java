// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;

final class DriveCurrentLimitAndPoseSyncTest {

  private static final Path NATIVE_LIB = Path.of("../yaps-native/build/libyaps_native.so");

  private static Path resolveNativeLib() {
    String configured = System.getProperty("yaps.native.library");
    if (configured != null && !configured.isBlank()) {
      return Path.of(configured);
    }
    return NATIVE_LIB;
  }

  @Test
  void holonomicReversalStaysWithinCurrentLimitsAndThermalBounds() {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(80.0, 60.0)
            .withBrownoutVoltageVolts(6.8)
            .build();
    try (YapsWorld world =
        Files.isRegularFile(resolveNativeLib())
            ? YapsWorld.create(cfg, resolveNativeLib())
            : YapsWorld.createHeadless(cfg)) {
      double minVolts = Double.POSITIVE_INFINITY;
      double maxCurrent = 0.0;
      double maxTemp = 0.0;
      for (int tick = 0; tick < 250; tick++) {
        double vx = tick < 125 ? 4.0 : -4.0;
        world.setHolonomicDriveTarget(vx, 0.0, 0.0);
        YapsWorldSnapshot snap = world.stepRobotPeriod();
        minVolts = Math.min(minVolts, snap.batteryVoltageVolts());
        maxCurrent = Math.max(maxCurrent, snap.totalSupplyCurrentAmps());
        maxTemp = Math.max(maxTemp, snap.peakMotorWindingTempCelsius());
      }
      assertTrue(maxCurrent <= 250.0, "maxCurrent=" + maxCurrent);
      assertTrue(minVolts > 7.2, "minVolts=" + minVolts);
      assertTrue(maxTemp < 70.0, "maxTemp=" + maxTemp);
      assertFalse(world.isBrownedOut());
    }
  }

  @Test
  void tightSupplyCurrentLimitCapsTotalCurrentDraw() {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(40.0, 20.0)
            .build();
    try (YapsWorld world = YapsWorld.createHeadless(cfg)) {
      world.setDriveModuleVoltages(12.0, 12.0, 12.0, 12.0);
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      assertTrue(snap.totalSupplyCurrentAmps() <= 87.0, "amps=" + snap.totalSupplyCurrentAmps());
    }
  }

  @Test
  void setRobotPoseSynchronizesHeadlessAndNativeWorldState() {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .build();
    try (YapsWorld world =
        Files.isRegularFile(resolveNativeLib())
            ? YapsWorld.create(cfg, resolveNativeLib())
            : YapsWorld.createHeadless(cfg)) {
      world.setRobotPose(5.67, 4.12, 0.25, 0.5, true);
      world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      assertEquals(5.67, snap.robotPoseBlueOrigin().xMeters(), 0.05);
      assertEquals(4.12, snap.robotPoseBlueOrigin().yMeters(), 0.05);
    }
  }
}
