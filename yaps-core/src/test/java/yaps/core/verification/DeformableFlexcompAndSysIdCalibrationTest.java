// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.gamepiece.DeformableGamePieceMjcfBuilder;
import yaps.core.gamepiece.DeformableGamePieceMjcfBuilder.FoamMaterialPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;

@SuppressWarnings("deprecation") // Also covers the older names.
final class DeformableFlexcompAndSysIdCalibrationTest {

  @Test
  void flexcompDeformableGamePieceCompilesAndStepsStablyInMujoco() {
    assertStepsStably(FoamMaterialPreset.MEDIUM_FOAM_SPHERE, 0.09);
  }

  @Test
  void flexcompFuelPresetStepsStablyInMujoco() {
    assertStepsStably(FoamMaterialPreset.FUEL_SPHERE, 0.075);
  }

  private static void assertStepsStably(final FoamMaterialPreset preset, final double radius) {
    String mjcf =
        DeformableGamePieceMjcfBuilder.create()
            .withMaterialPreset(preset)
            .withGeometry(radius, 0.50)
            .withGridResolution(3)
            .buildMjcf();
    assertTrue(mjcf.contains("<flexcomp name=\"foam_piece\""));
    assertTrue(mjcf.contains("<elasticity young="));

    Path nativeLib = NativeLibraryTestSupport.requireMujoco();
    SimulationWorldConfig cfg =
        new SimulationWorldConfig(
            SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED, 0.001, 2027L, 64, 16);
    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(nativeLib, cfg)) {
      bridge.loadMjcf(mjcf);
      int maxContacts = 0;
      for (int step = 0; step < 500; step++) {
        bridge.step(0.001);
        maxContacts = Math.max(maxContacts, bridge.activeContactCount());
      }
      assertTrue(maxContacts > 0, "Expected deformable foam game piece to contact carpet");
    }
  }

  @Test
  void sysIdCalibratorRecoversFeedforwardGainsWithinTwoPercent() {
    double trueKs = 0.24;
    double trueKv = 0.125;
    double trueKa = 0.018;
    Random rng = new Random(2027L);
    List<WpilogSysIdCalibrator.SysIdSample> samples = new ArrayList<>();
    double vel = 0.0;
    double dt = 0.02;
    for (int i = 0; i < 400; i++) {
      double t = i * dt;
      double accel = i < 150 ? 2.5 : (i < 250 ? 12.0 * Math.sin(t * 2.0) : -6.0);
      vel += accel * dt;
      if (Math.abs(vel) < 0.05) {
        vel = vel >= 0.0 ? 0.05 : -0.05;
      }
      double voltage =
          trueKs * Math.signum(vel) + trueKv * vel + trueKa * accel + rng.nextGaussian() * 0.015;
      samples.add(new WpilogSysIdCalibrator.SysIdSample(t, voltage, vel));
    }

    WpilogSysIdCalibrator.SysIdCalibrationResult result =
        WpilogSysIdCalibrator.fitFeedforward(samples);
    assertEquals(trueKs, result.kSVolts(), 0.015);
    assertEquals(trueKv, result.kVVoltsPerUnitVel(), 0.003);
    assertEquals(trueKa, result.kAVoltsPerUnitAccel(), 0.002);
    assertTrue(result.rmseVolts() < 0.05, "rmse=" + result.rmseVolts());
    assertTrue(result.rSquared() > 0.995, "r2=" + result.rSquared());
  }
}
