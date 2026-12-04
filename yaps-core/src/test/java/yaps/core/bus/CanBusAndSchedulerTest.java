// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Verification tests for deterministic CAN 2.0B / CAN FD transport timing, clock skew, seeded
 * reproducibility, and 1000 Hz / 250 Hz / 50 Hz multi-rate FRC scheduling.
 */
public final class CanBusAndSchedulerTest {

  @Test
  void identicalSeedsProduceBitExactCanDeliveryTimestamps() {
    final DeterministicCanBus first = new DeterministicCanBus(CanBusProfile.CAN_FD_SYSTEMCORE, 99L);
    final DeterministicCanBus second =
        new DeterministicCanBus(CanBusProfile.CAN_FD_SYSTEMCORE, 99L);

    for (int i = 0; i < 20; i++) {
      final double t = i * 0.004;
      first.transmit(1, 10, i * 1.5, t);
      second.transmit(1, 10, i * 1.5, t);
    }

    final List<SimulatedCanFrame> firstFrames = new ArrayList<>();
    final List<SimulatedCanFrame> secondFrames = new ArrayList<>();
    first.drainDeliveredFrames(1.0, firstFrames::add);
    second.drainDeliveredFrames(1.0, secondFrames::add);

    assertEquals(20, firstFrames.size());
    assertEquals(firstFrames, secondFrames);
  }

  @Test
  void canFdDeliversLowerLatencyThanClassicCanAndAppliesClockSkew() {
    final DeterministicCanBus canFd = new DeterministicCanBus(CanBusProfile.CAN_FD_SYSTEMCORE, 7L);
    final DeterministicCanBus canClassic = new DeterministicCanBus(CanBusProfile.CAN_CLASSIC, 7L);

    canFd.transmit(5, 1, 42.0, 1.0);
    canClassic.transmit(5, 1, 42.0, 1.0);

    final List<SimulatedCanFrame> fdOut = new ArrayList<>();
    final List<SimulatedCanFrame> classicOut = new ArrayList<>();
    canFd.drainDeliveredFrames(2.0, fdOut::add);
    canClassic.drainDeliveredFrames(2.0, classicOut::add);

    assertEquals(1, fdOut.size());
    assertEquals(1, classicOut.size());
    assertTrue(
        fdOut.get(0).deliveryTimestampSeconds() < classicOut.get(0).deliveryTimestampSeconds());
    assertEquals(1.000025, fdOut.get(0).sourceTimestampSeconds(), 1e-9);
  }

  @Test
  void multiRateSchedulerMaintainsExactOneKilohertzTwoFiftyHertzFiftyHertzCadence() {
    final SubstepSimulationScheduler scheduler = new SubstepSimulationScheduler();
    final int[] counts = new int[3];

    // Step 50 robot loops = 1.000 simulated second.
    for (int tick = 0; tick < 50; tick++) {
      scheduler.stepRobotPeriod(t -> counts[0]++, t -> counts[1]++, t -> counts[2]++);
    }

    assertEquals(1000, counts[0]);
    assertEquals(250, counts[1]);
    assertEquals(50, counts[2]);
    assertEquals(1000L, scheduler.totalSubsteps());
    assertEquals(250L, scheduler.totalOdometryTicks());
    assertEquals(50L, scheduler.totalRobotTicks());
    assertEquals(1.0, scheduler.simulatedTimeSeconds(), 1e-12);
  }
}
