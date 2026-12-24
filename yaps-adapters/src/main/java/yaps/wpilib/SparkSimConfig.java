// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import java.util.Objects;

/**
 * Settings for {@link SparkSimHooks}.
 *
 * <p>The defaults give the same run every time, on your computer and in CI: CAN frames arrive at
 * once, and sensor noise starts from a fixed seed.
 */
public final class SparkSimConfig {

  /** How REVLib simulates the CAN bus of all SPARKs. */
  public enum BusFidelity {
    /** Every frame arrives at once. */
    INSTANT("kInstant"),

    /** Frames take time and wait for each other, as on a real bus with 1 Mbit/s. */
    REALISTIC("kRealistic");

    private final String revName;

    BusFidelity(final String revName) {
      this.revName = revName;
    }

    String revName() {
      return revName;
    }
  }

  private BusFidelity busFidelity = BusFidelity.INSTANT;
  private long noiseSeed = 2026L;
  private boolean temperatureSim;

  /** Creates a config with an instant CAN bus, the noise seed 2026 and no motor heating. */
  public SparkSimConfig() {}

  /**
   * Sets how REVLib simulates the CAN bus.
   *
   * <p>REVLib itself switches to a realistic bus when the simulation GUI is open. YAPS always uses
   * this setting instead.
   *
   * @param fidelity bus model, {@link BusFidelity#INSTANT} by default
   * @return this config
   */
  public SparkSimConfig withBusFidelity(final BusFidelity fidelity) {
    this.busFidelity = Objects.requireNonNull(fidelity, "fidelity must not be null");
    return this;
  }

  /**
   * Sets the seed of REVLib's sensor noise. It does not turn the noise on: REVLib does that when
   * the simulation GUI is open.
   *
   * @param seed any number, 2026 by default
   * @return this config
   */
  public SparkSimConfig withNoiseSeed(final long seed) {
    this.noiseSeed = seed;
    return this;
  }

  /**
   * Sets whether REVLib heats up the motors, so that a SPARK can report a motor that is too hot.
   *
   * <p>This is REVLib's own estimate. It is separate from the motor temperature in YAPS.
   *
   * @param enabled {@code true} to simulate heating, {@code false} by default
   * @return this config
   */
  public SparkSimConfig withTemperatureSim(final boolean enabled) {
    this.temperatureSim = enabled;
    return this;
  }

  /**
   * Returns how REVLib simulates the CAN bus.
   *
   * @return bus model
   */
  public BusFidelity getBusFidelity() {
    return busFidelity;
  }

  /**
   * Returns the seed of REVLib's sensor noise.
   *
   * @return seed
   */
  public long getNoiseSeed() {
    return noiseSeed;
  }

  /**
   * Returns whether REVLib heats up the motors.
   *
   * @return {@code true} if it does
   */
  public boolean isTemperatureSim() {
    return temperatureSim;
  }
}
