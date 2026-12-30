// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

/** Verifies that arm limits, rolling friction and equality stiffness from the builder take hold. */
@SuppressWarnings("deprecation") // Also covers the older names.
final class MjcfSceneBuilderPhysicsTest {

  private static NativePhysicsBridge open(final String mjcf) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            SimulationWorldConfig.builder().withSubstepSeconds(0.002).build());
    bridge.loadMjcf(mjcf);
    return bridge;
  }

  private static double settledArmAngle(final ArticulatedArmSpec spec) {
    try (NativePhysicsBridge bridge =
        open(MjcfSceneBuilder.named("arm_scene").withArticulatedArm(spec).build())) {
      bridge.step(4.0);
      RigidBodySnapshot arm = bridge.readBodySnapshot(0);
      return 2.0 * Math.atan2(arm.quaternionY(), arm.quaternionW());
    }
  }

  @Test
  void armFallsToItsLimitOrHangsStraightDownWithoutOne() {
    ArticulatedArmSpec limited =
        new ArticulatedArmSpec("arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.05, 3.0, -0.5, 1.0);
    ArticulatedArmSpec free = new ArticulatedArmSpec("arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.05, 3.0);
    assertTrue(limited.hasAngleLimits());
    assertFalse(free.hasAngleLimits());
    assertEquals(1.0, settledArmAngle(limited), 0.02);
    assertEquals(0.5 * Math.PI, settledArmAngle(free), 0.02);
  }

  @Test
  void armRejectsReversedOrOneSidedLimits() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new ArticulatedArmSpec("arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.0, 0.0, 1.0, -1.0));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArticulatedArmSpec(
                "arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.0, 0.0, 0.0, Double.POSITIVE_INFINITY));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ArticulatedArmSpec("arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.0, 0.0, Double.NaN, 1.0));
  }

  @Test
  void rollingFrictionSlowsBallOnCarpet() {
    double radius = 0.12;
    String mjcf =
        MjcfSceneBuilder.named("rolling_scene")
            .withIntegrator("Euler")
            .withFieldBoundary(FieldBoundarySpec.STANDARD_FRC)
            .withFreeSphere("ball", 0.0, 0.0, radius, radius, 0.24, SurfaceMaterial.FOAM)
            .build();
    try (NativePhysicsBridge bridge = open(mjcf)) {
      // Rolling without slipping, so sliding friction has nothing to remove.
      bridge.setBodyVelocity(0, 1.0, 0.0, 0.0, 0.0, 1.0 / radius, 0.0);
      bridge.step(1.0);
      double speed = bridge.readBodySnapshot(0).linearVelocityXMps();
      // MuJoCo uses the larger rolling friction of the two, which is the 0.010 m of the carpet:
      // a = (5/7) * g * (0.010 m / r) = 0.584 m/s^2.
      assertEquals(1.0 - 0.584, speed, 0.07);
    }
  }

  /** The field presets and the surface materials used to disagree, for example on polycarbonate. */
  @Test
  void fieldPresetsReadTheirValuesFromTheSurfaceMaterials() {
    for (FieldMaterialPreset preset : FieldMaterialPreset.values()) {
      SurfaceMaterial surface = preset.surface();
      assertEquals(preset.name().toLowerCase(Locale.ROOT), surface.name());
      assertEquals(surface.friction(), preset.friction());
      assertEquals(surface.solref(), preset.solref());
      assertEquals(surface.solimp(), preset.solimp());
      assertEquals("priority=\"1\" " + surface.contactAttributes(), preset.contactAttributes());
    }
    assertSame(SurfaceMaterial.POLYCARBONATE, FieldMaterialPreset.POLYCARBONATE.surface());
    assertSame(SurfaceMaterial.FRC_CARPET, FieldMaterialPreset.FRC_CARPET.surface());
  }

  /** A robot that hangs still must not slide down a bar that is not steep enough to slip on. */
  @Test
  void steelAndChainHoldAHeavyHookOnASlopingBar() {
    // tan(15 deg) is 0.27, well below the friction of all three.
    assertTrue(creepOnSlopingBar(FieldMaterialPreset.STEEL) < 0.01);
    assertTrue(creepOnSlopingBar(FieldMaterialPreset.CHAIN) < 0.01);
    assertTrue(creepOnSlopingBar(FieldMaterialPreset.ALUMINUM) > 0.03);
  }

  /** Returns how far 52 kg on a crossbar slides in 10 s along a bar that slopes 15 degrees. */
  private static double creepOnSlopingBar(final FieldMaterialPreset material) {
    String mjcf =
        "<mujoco><compiler angle=\"degree\"/><option solver=\"Newton\"/><worldbody>"
            + "<geom type=\"capsule\" pos=\"0 0 1\" euler=\"0 75 0\" size=\"0.021 0.6\" "
            + material.contactAttributes()
            + "/><body name=\"hook\" pos=\"0 0 1.031\"><freejoint/>"
            + "<geom type=\"capsule\" euler=\"90 0 0\" size=\"0.008 0.05\" mass=\"0.3\"/>"
            + "<geom type=\"box\" pos=\"0 0 -0.5\" size=\"0.3 0.3 0.05\" mass=\"52\"/>"
            + "</body></worldbody></mujoco>";
    try (NativePhysicsBridge bridge = open(mjcf)) {
      bridge.step(5.0);
      double start = bridge.readBodySnapshot(0).positionXMeters();
      bridge.step(10.0);
      assertTrue(bridge.readBodySnapshot(0).positionZMeters() > 0.8, "the hook fell off");
      return Math.abs(bridge.readBodySnapshot(0).positionXMeters() - start);
    }
  }

  @Test
  void stiffnessScaleShortensTheTimeConstantAndKeepsTheDamping() {
    SurfaceMaterial stiffer = SurfaceMaterial.FUEL_FOAM.withStiffnessScale(1.21);
    assertEquals(
        SurfaceMaterial.FUEL_FOAM.contactTimeConstantSeconds() / 1.1,
        stiffer.contactTimeConstantSeconds(),
        1e-12);
    assertEquals(
        SurfaceMaterial.FUEL_FOAM.contactDampingRatio(), stiffer.contactDampingRatio(), 0.0);
    assertThrows(
        IllegalArgumentException.class, () -> SurfaceMaterial.FUEL_FOAM.withStiffnessScale(0.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new SurfaceMaterial("bad", 1.0, 0.0, 0.0, 0.02, 1.0, 0.9, 1.0, 0.001));
  }

  @Test
  void equalityTimeConstantIsNotBelowTwiceTheArenaTimestep() {
    String mjcf =
        MjcfSceneBuilder.named("elevator_scene")
            .withCascadingElevator(
                new CascadingElevatorSpec("elevator", 0.0, 0.0, 0.2, 3.0, 2.0, 0.8, 1.5, 2.0))
            .build();
    assertTrue(mjcf.contains("solref=\"0.004 1.0\""), mjcf);
    assertTrue(mjcf.contains("<compiler angle=\"radian\"/>"), mjcf);
  }
}
