// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

/**
 * Immutable configuration describing global physics parameters for a YAPS simulation world.
 *
 * <p>All quantities are expressed in SI units in the WPILib Center/Red NWU coordinate frame.
 *
 * @param gravityMetersPerSecondSquared vertical gravitational acceleration (default {@code
 *     -9.80665} m/s^2)
 * @param substepSeconds fixed internal physics substep duration (default {@code 0.001} s = 1 kHz)
 * @param deterministicSeed master seed driving all deterministic noise, jitter, and PRNG streams
 * @param maxBodies pre-allocated capacity for rigid and articulated bodies
 * @param maxActuators pre-allocated capacity for motor and actuator command slots
 */
public record SimulationWorldConfig(
    double gravityMetersPerSecondSquared,
    double substepSeconds,
    long deterministicSeed,
    int maxBodies,
    int maxActuators) {

  /** Standard Earth gravitational acceleration along the NWU Z-axis (m/s^2). */
  public static final double STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED = -9.80665;

  /** Default 1 kHz internal physics substep interval (seconds). */
  public static final double DEFAULT_SUBSTEP_SECONDS = 0.001;

  /** Validates all physical parameters fail-closed on construction. */
  public SimulationWorldConfig {
    if (!Double.isFinite(gravityMetersPerSecondSquared)) {
      throw new IllegalArgumentException("gravityMetersPerSecondSquared must be finite");
    }
    if (!Double.isFinite(substepSeconds) || substepSeconds < 1e-5 || substepSeconds > 0.02) {
      throw new IllegalArgumentException("substepSeconds must be finite in [1e-5, 0.02]");
    }
    if (maxBodies <= 0) {
      throw new IllegalArgumentException("maxBodies must be positive");
    }
    if (maxActuators < 0) {
      throw new IllegalArgumentException("maxActuators must be non-negative");
    }
  }

  /**
   * Creates a new YAMS-style fluent builder pre-populated with FRC competition defaults.
   *
   * @return fluent builder instance
   */
  public static Builder builder() {
    return new Builder();
  }

  /** Fluent builder for {@link SimulationWorldConfig}. */
  public static final class Builder {
    private double gravityMetersPerSecondSquared = STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED;
    private double substepSeconds = DEFAULT_SUBSTEP_SECONDS;
    private long deterministicSeed = 1L;
    private int maxBodies = 256;
    private int maxActuators = 128;

    private Builder() {}

    /**
     * Sets the vertical gravitational acceleration in m/s^2.
     *
     * @param gravity gravitational acceleration along +Z (negative downward)
     * @return this builder
     */
    public Builder withGravityMetersPerSecondSquared(final double gravity) {
      this.gravityMetersPerSecondSquared = gravity;
      return this;
    }

    /**
     * Sets the fixed internal physics substep duration in seconds.
     *
     * @param intervalSeconds fixed substep duration (recommended 0.001 s)
     * @return this builder
     */
    public Builder withSubstepSeconds(final double intervalSeconds) {
      this.substepSeconds = intervalSeconds;
      return this;
    }

    /**
     * Sets the master deterministic PRNG seed for sensor noise and CAN jitter.
     *
     * @param seed deterministic seed
     * @return this builder
     */
    public Builder withDeterministicSeed(final long seed) {
      this.deterministicSeed = seed;
      return this;
    }

    /**
     * Sets the pre-allocated rigid and articulated body capacity.
     *
     * @param capacity maximum body count
     * @return this builder
     */
    public Builder withMaxBodies(final int capacity) {
      this.maxBodies = capacity;
      return this;
    }

    /**
     * Sets the pre-allocated actuator command slot capacity.
     *
     * @param capacity maximum actuator count
     * @return this builder
     */
    public Builder withMaxActuators(final int capacity) {
      this.maxActuators = capacity;
      return this;
    }

    /**
     * Builds and validates the immutable {@link SimulationWorldConfig}.
     *
     * @return validated world configuration
     */
    public SimulationWorldConfig build() {
      return new SimulationWorldConfig(
          gravityMetersPerSecondSquared,
          substepSeconds,
          deterministicSeed,
          maxBodies,
          maxActuators);
    }
  }
}
