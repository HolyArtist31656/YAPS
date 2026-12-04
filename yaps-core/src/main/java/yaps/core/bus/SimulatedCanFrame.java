// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

/**
 * Immutable timestamped CAN status or control frame scheduled across a {@link DeterministicCanBus}.
 *
 * @param deviceId CAN device identifier (0-62)
 * @param signalId signal or frame type identifier
 * @param value payload numeric value in SI units
 * @param sourceTimestampSeconds device-clock timestamp (including skew) when sampled
 * @param deliveryTimestampSeconds controller-clock simulation time when frame arrives
 */
public record SimulatedCanFrame(
    int deviceId,
    int signalId,
    double value,
    double sourceTimestampSeconds,
    double deliveryTimestampSeconds) {}
