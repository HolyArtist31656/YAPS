// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import yaps.core.nativebridge.PhysicsKernelConfig;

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
 * @param workerThreads native solver threads: {@code 0} chooses automatically from the scene size
 *     and host CPU, {@code 1} runs single-threaded, and larger values set the MuJoCo worker pool
 *     size (at most {@value #MAX_WORKER_THREADS})
 * @deprecated Use {@link PhysicsKernelConfig}. This class never described a world, only the native
 *     kernel. For a world, see {@code SimWorldConfig}.
 */
@Deprecated
public record SimulationWorldConfig(
    double gravityMetersPerSecondSquared,
    double substepSeconds,
    long deterministicSeed,
    int maxBodies,
    int maxActuators,
    int workerThreads) {

  /** Standard Earth gravitational acceleration along the NWU Z-axis (m/s^2). */
  public static final double STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED =
      PhysicsKernelConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED;

  /** Default 1 kHz internal physics substep interval (seconds). */
  public static final double DEFAULT_SUBSTEP_SECONDS = PhysicsKernelConfig.DEFAULT_SUBSTEP_SECONDS;

  /** Worker thread setting that lets the native kernel choose. */
  public static final int AUTOMATIC_WORKER_THREADS = PhysicsKernelConfig.AUTOMATIC_WORKER_THREADS;

  /** Largest accepted worker thread count. */
  public static final int MAX_WORKER_THREADS = PhysicsKernelConfig.MAX_WORKER_THREADS;

  /** Validates all physical parameters fail-closed on construction. */
  public SimulationWorldConfig {
    // PhysicsKernelConfig has the same limits and throws if a value is outside of them.
    toKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        maxBodies,
        maxActuators,
        workerThreads);
  }

  /**
   * Converts this configuration to the format that replaces it.
   *
   * @return the same settings
   */
  public PhysicsKernelConfig toPhysicsKernelConfig() {
    return toKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        maxBodies,
        maxActuators,
        workerThreads);
  }

  private static PhysicsKernelConfig toKernelConfig(
      final double gravity,
      final double substep,
      final long seed,
      final int bodies,
      final int actuators,
      final int threads) {
    return new PhysicsKernelConfig(gravity, substep, seed, bodies, actuators, threads);
  }

  /**
   * Creates a configuration that chooses the worker thread count automatically.
   *
   * @param gravityMetersPerSecondSquared vertical gravitational acceleration in m/s^2
   * @param substepSeconds fixed internal physics substep duration in seconds
   * @param deterministicSeed master deterministic seed
   * @param maxBodies pre-allocated body capacity
   * @param maxActuators pre-allocated actuator command capacity
   */
  public SimulationWorldConfig(
      final double gravityMetersPerSecondSquared,
      final double substepSeconds,
      final long deterministicSeed,
      final int maxBodies,
      final int maxActuators) {
    this(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        maxBodies,
        maxActuators,
        AUTOMATIC_WORKER_THREADS);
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
    private int workerThreads = AUTOMATIC_WORKER_THREADS;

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
     * Sets the native solver thread count.
     *
     * @param threads {@code 0} for automatic, {@code 1} for single-threaded, or the MuJoCo worker
     *     pool size
     * @return this builder
     */
    public Builder withWorkerThreads(final int threads) {
      this.workerThreads = threads;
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
          maxActuators,
          workerThreads);
    }
  }
}
