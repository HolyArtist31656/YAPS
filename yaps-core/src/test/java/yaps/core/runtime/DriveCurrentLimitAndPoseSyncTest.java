// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;

@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class DriveCurrentLimitAndPoseSyncTest {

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
        Files.isRegularFile(NativeLibraryTestSupport.resolve())
            ? YapsWorld.create(cfg, NativeLibraryTestSupport.resolve())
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

  /** Drives at 3.5 m/s, then commands a stop and reports what the brakes did. */
  private static double[] brake(final double statorLimitAmps, final double supplyLimitAmps) {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(statorLimitAmps, supplyLimitAmps)
            .build();
    try (YapsWorld world = YapsWorld.createHeadless(cfg)) {
      double restingVolts = world.stepRobotPeriod().batteryVoltageVolts();
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      for (int tick = 0; tick < 300; tick++) {
        world.setHolonomicDriveTarget(3.5, 0.0, 0.0);
        snap = world.stepRobotPeriod();
      }
      double minCurrent = Double.POSITIVE_INFINITY;
      double maxVolts = 0.0;
      double peakDeceleration = 0.0;
      for (int tick = 0; tick < 10; tick++) {
        world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
        snap = world.stepRobotPeriod();
        minCurrent = Math.min(minCurrent, snap.totalSupplyCurrentAmps());
        maxVolts = Math.max(maxVolts, snap.batteryVoltageVolts());
        peakDeceleration = Math.max(peakDeceleration, -snap.imuSample().accelXMpsSq());
      }
      return new double[] {minCurrent, maxVolts - restingVolts, peakDeceleration};
    }
  }

  @Test
  void brakingReturnsCurrentAndObeysTheStatorLimit() {
    // The front wheels carry most of the load, so their motors need about 100 A to use it.
    double[] strong = brake(120.0, 100.0);
    assertTrue(strong[0] < -30.0, "Braking should charge the battery, amps=" + strong[0]);
    assertTrue(strong[1] > 0.0, "Charging should raise the bus voltage, change=" + strong[1]);
    double grip = SwerveWheelPreset.BILLET_BLUE_NITRILE.staticFrictionLongitudinal() * 9.80665;
    assertEquals(grip, strong[2], 0.6);

    // Force at the rim of four motors at 20 A plus their 2 A of drag, then 18 N s/m rolling loss.
    double[] weak = brake(20.0, 60.0);
    double motorForce =
        4.0
            * 22.0
            * BrushlessMotorPreset.KRAKEN_X60_FOC.torqueConstantNmPerAmp()
            * RobotSimulationConfig.DEFAULT_DRIVE_GEAR_RATIO
            / RobotSimulationConfig.DEFAULT_WHEEL_RADIUS_METERS;
    assertEquals((motorForce + 18.0 * 3.3) / 56.0, weak[2], 0.4);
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
        Files.isRegularFile(NativeLibraryTestSupport.resolve())
            ? YapsWorld.create(cfg, NativeLibraryTestSupport.resolve())
            : YapsWorld.createHeadless(cfg)) {
      world.setRobotPose(5.67, 4.12, 0.25, 0.5, true);
      world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      assertEquals(5.67, snap.robotPoseBlueOrigin().xMeters(), 0.05);
      assertEquals(4.12, snap.robotPoseBlueOrigin().yMeters(), 0.05);
    }
  }
}
