// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

/** Verifies that the native worker thread count is configurable and does not change results. */
@SuppressWarnings("deprecation") // Also covers the older names.
final class ArenaWorkerCountDeterminismTest {

  private static final int STACK_COUNT = 12;
  private static final int BALLS_PER_STACK = 3;
  private static final int BODY_COUNT = STACK_COUNT * BALLS_PER_STACK;

  /** Leaning stacks of balls that topple into each other, so contacts form and break. */
  private static String toppleSceneMjcf() {
    StringBuilder xml =
        new StringBuilder(
            "<mujoco><worldbody><geom name=\"floor\" type=\"plane\" size=\"10 10 0.1\"/>");
    for (int stack = 0; stack < STACK_COUNT; stack++) {
      for (int level = 0; level < BALLS_PER_STACK; level++) {
        xml.append(
            String.format(
                Locale.ROOT,
                "<body pos=\"%.3f %.3f %.3f\"><freejoint/>"
                    + "<geom type=\"sphere\" size=\"0.075\" mass=\"0.2\"/></body>",
                0.2 * (stack % 4) + 0.02 * level,
                0.2 * Math.floorDiv(stack, 4) + 0.01 * level,
                0.08 + 0.16 * level));
      }
    }
    return xml.append("</worldbody></mujoco>").toString();
  }

  private static List<RigidBodySnapshot> simulate(final Path library, final int workerThreads) {
    SimulationWorldConfig config =
        SimulationWorldConfig.builder()
            .withSubstepSeconds(0.002)
            .withMaxBodies(BODY_COUNT)
            .withWorkerThreads(workerThreads)
            .build();
    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(library, config)) {
      bridge.loadMjcf(toppleSceneMjcf());
      int maxContacts = 0;
      for (int tick = 0; tick < 50; tick++) {
        bridge.step(0.02);
        maxContacts = Math.max(maxContacts, bridge.activeContactCount());
      }
      assertTrue(maxContacts >= STACK_COUNT, "Scene must exercise contacts: " + maxContacts);
      assertEquals(BODY_COUNT, bridge.bodyCount());
      List<RigidBodySnapshot> snapshots = new ArrayList<>();
      for (int body = 0; body < BODY_COUNT; body++) {
        snapshots.add(bridge.readBodySnapshot(body));
      }
      return snapshots;
    }
  }

  @Test
  void oneAndTwoWorkerThreadsProduceIdenticalFiniteStates() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    List<RigidBodySnapshot> single = simulate(library, 1);
    for (RigidBodySnapshot body : single) {
      assertTrue(
          Double.isFinite(body.positionXMeters())
              && Double.isFinite(body.positionYMeters())
              && Double.isFinite(body.positionZMeters())
              && Double.isFinite(body.angularVelocityZRps()),
          body.toString());
    }
    // Record equality uses Double.compare, so there is no tolerance here.
    assertEquals(single, simulate(library, 2));
    assertEquals(single, simulate(library, 2));
  }

  @Test
  void workerThreadSettingIsValidatedAndDefaultsToAutomatic() {
    assertEquals(
        SimulationWorldConfig.AUTOMATIC_WORKER_THREADS,
        new SimulationWorldConfig(-9.80665, 0.001, 1L, 8, 8).workerThreads());
    assertEquals(
        SimulationWorldConfig.AUTOMATIC_WORKER_THREADS,
        SimulationWorldConfig.builder().build().workerThreads());
    assertThrows(
        IllegalArgumentException.class,
        () -> SimulationWorldConfig.builder().withWorkerThreads(-1).build());
    assertThrows(
        IllegalArgumentException.class,
        () ->
            SimulationWorldConfig.builder()
                .withWorkerThreads(SimulationWorldConfig.MAX_WORKER_THREADS + 1)
                .build());
  }
}
