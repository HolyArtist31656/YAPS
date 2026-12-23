// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.management.ManagementFactory;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;

/** Verifies that the 1 kHz loop creates no garbage besides the IMU sample it publishes. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class ArenaSteppingAllocationTest {

  /** One {@code ImuSample}: an object header and six doubles, rounded up to 8 bytes. */
  private static final long IMU_SAMPLE_BYTES = 64L;

  private static final int WINDOW_SUBSTEPS = 400;
  private static final int MAX_WINDOWS = 60;

  @Test
  void warmSubstepsAllocateOnlyThePublishedImuSample() {
    assertWarmSubstepsAllocateOnlyTheImuSample(
        world -> world.setHolonomicDriveTarget(1.5, 0.3, 1.0));
  }

  @Test
  void steeredVoltageDriveAllocatesNothingMore() {
    assertWarmSubstepsAllocateOnlyTheImuSample(
        world -> world.setDriveModuleInputs(4.0, 5.0, 3.0, 4.0, 0.4, 0.6, 0.3, 0.5));
  }

  private static void assertWarmSubstepsAllocateOnlyTheImuSample(
      final Consumer<YapsWorld> primaryRobotCommand) {
    Assumptions.assumeTrue(
        ManagementFactory.getThreadMXBean() instanceof com.sun.management.ThreadMXBean,
        "This JVM does not report allocated bytes per thread");
    var threads = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
    try (YapsWorld world =
        YapsWorld.createArena(
            RobotSimulationConfig.builder().build(),
            NativeLibraryTestSupport.requireMujoco(),
            6,
            24,
            ArenaTestScenes.RADIUS,
            ArenaTestScenes.MASS,
            List.of(),
            ArenaTestScenes.rebuiltField())) {
      primaryRobotCommand.accept(world);
      for (int robot = 1; robot < 6; robot++) {
        world.setRobotHolonomicDriveTarget(robot, robot < 3 ? 1.5 : -1.5, 0.3, 1.0);
      }
      // Compilation happens at an unknown time, so keep the best window instead of a fixed warm-up.
      long best = Long.MAX_VALUE;
      double time = 0.0;
      for (int window = 0; window < MAX_WINDOWS && best > IMU_SAMPLE_BYTES; window++) {
        long before = threads.getCurrentThreadAllocatedBytes();
        for (int i = 0; i < WINDOW_SUBSTEPS; i++) {
          time += 0.001;
          world.stepInnerSubstep(time);
        }
        long used = threads.getCurrentThreadAllocatedBytes() - before;
        best = Math.min(best, Math.ceilDiv(used, WINDOW_SUBSTEPS));
      }
      assertTrue(best <= IMU_SAMPLE_BYTES, "bytes per substep: " + best);
    }
  }
}
