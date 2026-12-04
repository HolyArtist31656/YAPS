// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

import java.util.Objects;

/**
 * Physical and protocol timing profile for an FRC CAN bus (classic CAN 2.0B or SystemCore/CANivore
 * CAN FD).
 *
 * @param name descriptive bus profile name
 * @param nominalBitrateBitsPerSecond effective data bitrate in bits/second
 * @param averageFrameBits average frame size including arbitration and CRC overhead in bits
 * @param baseLatencySeconds nominal one-way transport latency in seconds
 * @param jitterStdDevSeconds deterministic transport jitter standard deviation in seconds
 * @param clockSkewPpm device-to-controller oscillator clock skew in parts per million
 * @param saturationThresholdFraction bus utilization fraction above which frame drops begin
 */
public record CanBusProfile(
    String name,
    double nominalBitrateBitsPerSecond,
    double averageFrameBits,
    double baseLatencySeconds,
    double jitterStdDevSeconds,
    double clockSkewPpm,
    double saturationThresholdFraction) {

  /** SystemCore native CAN FD / CTRE CANivore high-rate bus profile. */
  public static final CanBusProfile CAN_FD_SYSTEMCORE =
      new CanBusProfile("can_fd_systemcore", 5_000_000.0, 256.0, 0.00075, 0.00020, 25.0, 0.85);

  /** Legacy 1 Mbps CAN 2.0B bus profile. */
  public static final CanBusProfile CAN_CLASSIC =
      new CanBusProfile("can_classic", 1_000_000.0, 128.0, 0.00250, 0.00060, 40.0, 0.75);

  /** Validates all CAN bus timing parameters fail-closed. */
  public CanBusProfile {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositive("nominalBitrateBitsPerSecond", nominalBitrateBitsPerSecond);
    requirePositive("averageFrameBits", averageFrameBits);
    requireNonNegative("baseLatencySeconds", baseLatencySeconds);
    requireNonNegative("jitterStdDevSeconds", jitterStdDevSeconds);
    if (!Double.isFinite(clockSkewPpm)) {
      throw new IllegalArgumentException("clockSkewPpm must be finite");
    }
    if (!Double.isFinite(saturationThresholdFraction)
        || saturationThresholdFraction <= 0.0
        || saturationThresholdFraction > 1.0) {
      throw new IllegalArgumentException("saturationThresholdFraction must be in (0, 1]");
    }
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }

  private static void requireNonNegative(final String field, final double value) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(field + " must be finite and non-negative");
    }
  }
}
