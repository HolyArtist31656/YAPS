// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

import java.util.Comparator;
import java.util.Objects;
import java.util.PriorityQueue;
import java.util.SplittableRandom;
import java.util.function.Consumer;

/**
 * Deterministic CAN 2.0B / CAN FD bus transport simulator modeling latency, seeded Gaussian jitter,
 * device oscillator clock skew, sliding-window utilization, and saturation packet drops.
 */
public final class DeterministicCanBus {

  private static final double UTILIZATION_WINDOW_SECONDS = 0.1;

  private final CanBusProfile profile;
  private final SplittableRandom random;
  private final PriorityQueue<SimulatedCanFrame> inFlightFrames;
  private final PriorityQueue<Double> recentTransmitTimes;

  private long transmittedFrameCount;
  private long droppedFrameCount;

  /**
   * Creates a deterministic CAN bus simulator with an explicit PRNG seed.
   *
   * @param profile validated CAN bus timing profile
   * @param deterministicSeed master seed for reproducible jitter and saturation drops
   */
  public DeterministicCanBus(final CanBusProfile profile, final long deterministicSeed) {
    this.profile = Objects.requireNonNull(profile, "profile");
    this.random = new SplittableRandom(deterministicSeed);
    this.inFlightFrames =
        new PriorityQueue<>(
            Comparator.comparingDouble(SimulatedCanFrame::deliveryTimestampSeconds));
    this.recentTransmitTimes = new PriorityQueue<>();
  }

  /**
   * Enqueues a CAN frame at {@code currentSimTimeSeconds}, applying bus utilization checks, clock
   * skew, nominal latency, and seeded jitter.
   *
   * @param deviceId CAN device ID
   * @param signalId signal identifier
   * @param value finite payload value
   * @param currentSimTimeSeconds current simulation clock in seconds
   * @return {@code true} if accepted on the bus, {@code false} if dropped due to saturation
   */
  public boolean transmit(
      final int deviceId,
      final int signalId,
      final double value,
      final double currentSimTimeSeconds) {
    if (!Double.isFinite(value)
        || !Double.isFinite(currentSimTimeSeconds)
        || currentSimTimeSeconds < 0.0) {
      throw new IllegalArgumentException("CAN transmit value and time must be finite");
    }

    pruneUtilizationWindow(currentSimTimeSeconds);
    final double utilization = busUtilizationFraction();
    if (utilization > profile.saturationThresholdFraction()) {
      final double dropProbability =
          StrictMath.min(
              1.0,
              (utilization - profile.saturationThresholdFraction())
                  / StrictMath.max(1e-6, 1.0 - profile.saturationThresholdFraction()));
      if (random.nextDouble() < dropProbability) {
        droppedFrameCount++;
        return false;
      }
    }

    recentTransmitTimes.add(currentSimTimeSeconds);
    transmittedFrameCount++;

    final double jitterSeconds = nextDeterministicGaussian() * profile.jitterStdDevSeconds();
    final double totalLatency = StrictMath.max(0.0, profile.baseLatencySeconds() + jitterSeconds);
    final double skewedSourceTime = currentSimTimeSeconds * (1.0 + profile.clockSkewPpm() * 1e-6);
    final double deliveryTime = currentSimTimeSeconds + totalLatency;

    inFlightFrames.add(
        new SimulatedCanFrame(deviceId, signalId, value, skewedSourceTime, deliveryTime));
    return true;
  }

  /**
   * Delivers all in-flight frames whose arrival timestamp is at or before {@code
   * currentSimTimeSeconds} in deterministic arrival order.
   *
   * @param currentSimTimeSeconds current simulation clock in seconds
   * @param receiver consumer receiving each delivered frame
   * @return number of frames delivered
   */
  public int drainDeliveredFrames(
      final double currentSimTimeSeconds, final Consumer<SimulatedCanFrame> receiver) {
    Objects.requireNonNull(receiver, "receiver");
    int delivered = 0;
    while (!inFlightFrames.isEmpty()) {
      final SimulatedCanFrame next = inFlightFrames.peek();
      if (next == null || next.deliveryTimestampSeconds() > currentSimTimeSeconds) {
        break;
      }
      inFlightFrames.poll();
      receiver.accept(next);
      delivered++;
    }
    return delivered;
  }

  /**
   * Computes current sliding-window bus utilization as a fraction of nominal bitrate.
   *
   * @return utilization fraction (may exceed 1.0 under severe overload)
   */
  public double busUtilizationFraction() {
    final double bitsInWindow = recentTransmitTimes.size() * profile.averageFrameBits();
    final double windowCapacityBits =
        profile.nominalBitrateBitsPerSecond() * UTILIZATION_WINDOW_SECONDS;
    return bitsInWindow / windowCapacityBits;
  }

  /**
   * Returns total frames accepted onto the bus.
   *
   * @return transmitted frame count
   */
  public long transmittedFrameCount() {
    return transmittedFrameCount;
  }

  /**
   * Returns total frames dropped due to bus saturation.
   *
   * @return dropped frame count
   */
  public long droppedFrameCount() {
    return droppedFrameCount;
  }

  private void pruneUtilizationWindow(final double currentSimTimeSeconds) {
    final double cutoff = currentSimTimeSeconds - UTILIZATION_WINDOW_SECONDS;
    while (!recentTransmitTimes.isEmpty()) {
      final Double oldest = recentTransmitTimes.peek();
      if (oldest == null || oldest >= cutoff) {
        break;
      }
      recentTransmitTimes.poll();
    }
  }

  private double nextDeterministicGaussian() {
    // Box-Muller transform using StrictMath for deterministic cross-platform samples.
    final double u1 = StrictMath.max(1e-12, random.nextDouble());
    final double u2 = random.nextDouble();
    return StrictMath.sqrt(-2.0 * StrictMath.log(u1)) * StrictMath.cos(2.0 * StrictMath.PI * u2);
  }
}
