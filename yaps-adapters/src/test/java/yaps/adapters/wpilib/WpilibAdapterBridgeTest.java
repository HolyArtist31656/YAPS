// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

/** Verification tests for WPILib swerve bridge and native library loader. */
final class WpilibAdapterBridgeTest {

  @Test
  void swerveSimBridgeUpdatesBusVoltageAndAdvantageScopePose() {
    double[] lastBusVolts = new double[1];
    int[] lastPoseLength = new int[1];

    WpilibMotorControllerAdapter fl =
        new WpilibMotorControllerAdapter("fl", () -> 6.0, (p, v, b, t) -> {});
    WpilibMotorControllerAdapter fr =
        new WpilibMotorControllerAdapter("fr", () -> 6.0, (p, v, b, t) -> {});
    WpilibMotorControllerAdapter bl =
        new WpilibMotorControllerAdapter("bl", () -> 6.0, (p, v, b, t) -> {});
    WpilibMotorControllerAdapter br =
        new WpilibMotorControllerAdapter("br", () -> 6.0, (p, v, b, t) -> {});

    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(1337L)
            .build();

    try (WpilibSwerveSimBridge bridge =
        new WpilibSwerveSimBridge(
            YapsWorld.createHeadless(config),
            fl,
            fr,
            bl,
            br,
            v -> lastBusVolts[0] = v,
            pose -> lastPoseLength[0] = pose.length)) {
      YapsWorldSnapshot snap = bridge.update();
      for (int i = 1; i < 10; i++) {
        snap = bridge.update();
      }
      assertEquals(0.2, snap.simulatedTimeSeconds(), 1.0e-9);
      assertTrue(lastBusVolts[0] > 6.0 && lastBusVolts[0] < 12.8);
      assertEquals(7, lastPoseLength[0]);
      assertTrue(snap.robotPoseBlueOrigin().xMeters() > 2.05);
    }
  }

  @Test
  void nativeLoaderFindsPlatformBinaryWhenConfigured() {
    assertTrue(YapsNativeLoader.platformLibraryFileName().contains("yaps_native"));
    if (System.getProperty(YapsNativeLoader.LIBRARY_PROPERTY) != null) {
      assertTrue(YapsNativeLoader.resolveLibraryPath().isPresent());
    }
  }
}
