// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

/** Verifies that arm limits, rolling friction and equality stiffness from the builder take hold. */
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
      bridge.step(2.0);
      double speed = bridge.readBodySnapshot(0).linearVelocityXMps();
      // Rolling resistance: a = (5/7) * g * (0.003 m / r) = 0.175 m/s^2.
      assertEquals(1.0 - 2.0 * 0.175, speed, 0.07);
    }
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
