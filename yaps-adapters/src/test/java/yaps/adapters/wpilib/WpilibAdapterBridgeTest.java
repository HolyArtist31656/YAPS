// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

/** Verification tests for WPILib swerve bridge and native library loader. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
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
  void motorPresetsMatchThePublishedWpilibArtifact() {
    // The published alpha-8 artifact has no NEO 2.0 factory yet, so NEO_2 is not listed here.
    Map<BrushlessMotorPreset, DCMotor> motors =
        Map.of(
            BrushlessMotorPreset.KRAKEN_X60_TRAPEZOIDAL, DCMotor.getKrakenX60(1),
            BrushlessMotorPreset.KRAKEN_X60_FOC, DCMotor.getKrakenX60Foc(1),
            BrushlessMotorPreset.KRAKEN_X44_TRAPEZOIDAL, DCMotor.getKrakenX44(1),
            BrushlessMotorPreset.KRAKEN_X44_FOC, DCMotor.getKrakenX44Foc(1),
            BrushlessMotorPreset.MINION, DCMotor.getMinion(1),
            BrushlessMotorPreset.NEO, DCMotor.getNeo(1),
            BrushlessMotorPreset.NEO_VORTEX, DCMotor.getNeoVortex(1),
            BrushlessMotorPreset.FALCON_500_TRAPEZOIDAL, DCMotor.getFalcon500(1),
            BrushlessMotorPreset.FALCON_500_FOC, DCMotor.getFalcon500Foc(1));
    motors.forEach(
        (preset, motor) -> {
          assertEquals(1.0, preset.nominalResistanceOhms() / motor.R, 0.001, preset.name());
          assertEquals(1.0, preset.torqueConstantNmPerAmp() / motor.Kt, 0.001, preset.name());
          assertEquals(1.0, preset.kvRadPerSecPerVolt() / motor.Kv, 0.001, preset.name());
          assertEquals(1.0, preset.freeCurrentAmps() / motor.freeCurrent, 0.001, preset.name());
          assertEquals(1.0, preset.stallTorqueNm() / motor.stallTorque, 0.001, preset.name());
        });
  }

  @Test
  void nativeLoaderFindsPlatformBinaryWhenConfigured() {
    assertTrue(YapsNativeLoader.platformLibraryFileName().contains("yaps_native"));
    if (System.getProperty(YapsNativeLoader.LIBRARY_PROPERTY) != null) {
      assertTrue(YapsNativeLoader.resolveLibraryPath().isPresent());
    }
  }
}
