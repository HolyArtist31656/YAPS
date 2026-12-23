// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import yaps.core.config.SimulationWorldConfig;

/** Verifies that native solver, capacity and MJCF failures reach Java instead of reporting OK. */
@SuppressWarnings("deprecation") // Also covers the older names.
final class NativeSolverDivergenceReportingTest {

  private static final double EXTREME_FORCE_NEWTONS = 1.0e15;

  private static final String FREE_SPHERES_MJCF =
      """
      <mujoco model="free_spheres">
        <worldbody>
          <body name="first" pos="0 0 5">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
          <body name="second" pos="3 0 5">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static NativePhysicsBridge openBridge(final int maxBodies) {
    return NativePhysicsBridge.open(
        NativeLibraryTestSupport.requireMujoco(),
        SimulationWorldConfig.builder().withMaxBodies(maxBodies).build());
  }

  /** Runs a call that must throw {@link IllegalStateException} and returns its message. */
  private static String failureMessage(final Executable call) {
    return String.valueOf(assertThrows(IllegalStateException.class, call).getMessage());
  }

  @Test
  void divergenceThrowsAndStaysLatchedUntilMjcfIsReloaded() {
    try (NativePhysicsBridge bridge = openBridge(8)) {
      bridge.loadMjcf(FREE_SPHERES_MJCF);
      bridge.step(0.02);
      assertEquals(2, bridge.bodyCount());

      bridge.setBodyWrench(0, EXTREME_FORCE_NEWTONS, 0.0, 0.0, 0.0, 0.0, 0.0);
      String first = failureMessage(() -> bridge.step(0.02));
      assertTrue(first.contains("mjWARN_BADQACC"), first);
      assertEquals(0, bridge.bodyCount(), "Snapshots from before the failure must not be readable");
      assertThrows(IndexOutOfBoundsException.class, () -> bridge.readBodySnapshot(0));

      // Removing the cause is not enough: MuJoCo has already reset the world state.
      bridge.setBodyWrench(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
      String latched = failureMessage(() -> bridge.step(0.02));
      assertTrue(latched.contains("earlier solver divergence"), latched);

      bridge.loadMjcf(FREE_SPHERES_MJCF);
      bridge.step(0.02);
      assertEquals(2, bridge.bodyCount());
      assertEquals(20L, bridge.totalSubstepsExecuted());
      assertEquals(0.02, bridge.simulatedTimeSeconds(), 1e-12);
      assertEquals(0, bridge.contactBufferFullWarnings());
      assertEquals(0, bridge.constraintBufferFullWarnings());
    }
  }

  @Test
  void badStateIntegratedByTheFinalSubstepIsReported() {
    try (NativePhysicsBridge bridge = openBridge(8)) {
      bridge.loadMjcf(FREE_SPHERES_MJCF);
      // Just under MuJoCo's 1e10 limit, so one substep of motion pushes the position past it.
      bridge.setBodyPose(0, 9.9999999e9, 0.0, 5.0, 1.0, 0.0, 0.0, 0.0, true);
      bridge.setBodyVelocity(0, 9.0e9, 0.0, 0.0, 0.0, 0.0, 0.0);
      String failure = failureMessage(() -> bridge.step(0.001));
      assertTrue(failure.contains("mjWARN_BADQPOS"), failure);
    }
  }

  @Test
  void malformedMjcfReportsNativeDetailAndKeepsThePreviousScene() {
    try (NativePhysicsBridge bridge = openBridge(8)) {
      bridge.loadMjcf(FREE_SPHERES_MJCF);

      String parse =
          failureMessage(
              () -> bridge.loadMjcf("<mujoco><worldbody><not_an_element/></worldbody></mujoco>"));
      assertTrue(parse.contains("not_an_element"), parse);

      String compile =
          failureMessage(
              () ->
                  bridge.loadMjcf(
                      "<mujoco><worldbody><body name=\"massless_arm\"><freejoint/></body>"
                          + "</worldbody></mujoco>"));
      assertTrue(compile.contains("compile error"), compile);
      assertTrue(compile.contains("massless_arm"), compile);

      bridge.step(0.001);
      assertEquals(2, bridge.bodyCount());
    }
  }

  @Test
  void sceneLargerThanSnapshotCapacityThrowsInsteadOfDroppingBodies() {
    try (NativePhysicsBridge bridge = openBridge(1)) {
      bridge.loadMjcf(FREE_SPHERES_MJCF);
      String failure = failureMessage(() -> bridge.step(0.001));
      assertTrue(failure.contains("2 dynamic bodies"), failure);
      assertEquals(0L, bridge.totalSubstepsExecuted());
    }
  }
}
