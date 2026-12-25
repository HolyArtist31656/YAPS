// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;

/**
 * Checks that every CAN time is in seconds.
 *
 * <p>A factor of 1000 between seconds, milliseconds, microseconds and nanoseconds still gives
 * ordered, repeatable timestamps, so only absolute times can find it.
 */
final class CanBusTimebasePropertyTest {

  private static final long SEED = 0x43414E_2027L;
  private static final int TRIALS = 500;

  private static CanBusProfile withoutJitter(final double latencySeconds, final double skewPpm) {
    return new CanBusProfile("exact", 5_000_000.0, 256.0, latencySeconds, 0.0, skewPpm, 1.0);
  }

  private static List<SimulatedCanFrame> drain(final DeterministicCanBus bus, final double until) {
    List<SimulatedCanFrame> frames = new ArrayList<>();
    bus.drainDeliveredFrames(until, frames::add);
    return frames;
  }

  @Test
  void aFrameArrivesExactlyOneLatencyAfterItWasSent() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      double latency = random.nextDouble(100.0e-6, 5.0e-3);
      double skewPpm = random.nextDouble(5.0, 100.0) * (random.nextBoolean() ? 1.0 : -1.0);
      double sentAt = random.nextDouble(1.0, 150.0);
      String label = "trial " + i + ": latency " + latency + ", skew " + skewPpm + ", " + sentAt;
      DeterministicCanBus bus = new DeterministicCanBus(withoutJitter(latency, skewPpm), i);
      assertTrue(bus.transmit(3, 7, 1.5, sentAt), label);

      assertEquals(List.of(), drain(bus, sentAt + 0.99 * latency), label + ": too early");
      List<SimulatedCanFrame> frames = drain(bus, sentAt + 1.01 * latency);
      assertEquals(1, frames.size(), label + ": too late");
      SimulatedCanFrame frame = frames.getFirst();
      assertEquals(sentAt + latency, frame.deliveryTimestampSeconds(), 1.0e-12, label);

      // A clock that is 1 ppm fast gains 1 microsecond every second.
      double gainedMicroseconds = (frame.sourceTimestampSeconds() - sentAt) * 1.0e6;
      assertEquals(skewPpm * sentAt, gainedMicroseconds, 1.0e-4, label);
    }
  }

  @Test
  void theBuiltInProfilesHaveSubMillisecondAndMillisecondLatency() {
    assertMeanLatencyMicroseconds(750.0, CanBusProfile.CAN_FD_SYSTEMCORE);
    assertMeanLatencyMicroseconds(2500.0, CanBusProfile.CAN_CLASSIC);
  }

  private static void assertMeanLatencyMicroseconds(
      final double expected, final CanBusProfile profile) {
    DeterministicCanBus bus = new DeterministicCanBus(profile, SEED);
    int count = 4000;
    double sum = 0.0;
    double sumOfSquares = 0.0;
    for (int i = 0; i < count; i++) {
      double sentAt = i * 0.01;
      assertTrue(bus.transmit(1, 1, i, sentAt));
      List<SimulatedCanFrame> frames = drain(bus, sentAt + 0.0099);
      assertEquals(1, frames.size(), profile.name() + " frame " + i);
      double latency = (frames.getFirst().deliveryTimestampSeconds() - sentAt) * 1.0e6;
      sum += latency;
      sumOfSquares += latency * latency;
    }
    double mean = sum / count;
    double deviation = Math.sqrt(sumOfSquares / count - mean * mean);
    double jitter = profile.jitterStdDevSeconds() * 1.0e6;
    assertEquals(expected, mean, 5.0 * jitter / Math.sqrt(count), profile.name());
    assertEquals(jitter, deviation, 0.1 * jitter, profile.name());
  }

  @Test
  void utilizationIsTheShareOfTheBitsThatFitInTheLastTenthOfASecond() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      double bitrate = random.nextDouble(1.0e6, 8.0e6);
      double frameBits = random.nextDouble(64.0, 512.0);
      int count = random.nextInt(1, 60);
      CanBusProfile profile = new CanBusProfile("load", bitrate, frameBits, 0.001, 0.0, 0.0, 1.0);
      DeterministicCanBus bus = new DeterministicCanBus(profile, i);
      for (int frame = 0; frame < count; frame++) {
        assertTrue(bus.transmit(1, frame, 0.0, 1.0 + 0.09 * frame / count));
      }
      double expected = count * frameBits / (0.1 * bitrate);
      assertEquals(expected, bus.busUtilizationFraction(), 1.0e-12, "trial " + i);

      // One tenth of a second later only the new frame counts.
      assertTrue(bus.transmit(1, 0, 0.0, 1.2));
      assertEquals(
          frameBits / (0.1 * bitrate), bus.busUtilizationFraction(), 1.0e-12, "trial " + i);
    }
  }

  @Test
  void theSchedulerReportsSecondsAtEveryRate() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < 100; i++) {
      double substep = random.nextDouble(0.5e-3, 5.0e-3);
      int perOdometry = random.nextInt(1, 6);
      int perRobot = perOdometry * random.nextInt(1, 6);
      SubstepSimulationScheduler scheduler =
          new SubstepSimulationScheduler(substep, perOdometry, perRobot);
      List<Double> physics = new ArrayList<>();
      List<Double> odometry = new ArrayList<>();
      List<Double> robot = new ArrayList<>();
      for (int tick = 0; tick < 5; tick++) {
        scheduler.stepRobotPeriod(physics::add, odometry::add, robot::add);
      }
      assertTimes(substep, 5 * perRobot, physics, "trial " + i + " physics");
      assertTimes(
          substep * perOdometry, 5 * perRobot / perOdometry, odometry, "trial " + i + " odometry");
      assertTimes(substep * perRobot, 5, robot, "trial " + i + " robot");
      assertEquals(5 * perRobot * substep, scheduler.simulatedTimeSeconds(), 1.0e-12);
    }
  }

  private static void assertTimes(
      final double period, final int count, final List<Double> times, final String label) {
    assertEquals(count, times.size(), label);
    for (int i = 0; i < count; i++) {
      assertEquals((i + 1) * period, times.get(i), 1.0e-12, label + " " + i);
    }
  }
}
