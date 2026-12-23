// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * Settings of the native MuJoCo kernel behind one {@link NativePhysicsBridge}.
 *
 * <p>Robot code does not need this class, because {@code SimWorld} chooses these values itself. To
 * load your own MJCF, start from the defaults and change what differs:
 *
 * <pre>{@code
 * PhysicsKernelConfig config = new PhysicsKernelConfig().withSubstepSeconds(0.002);
 * }</pre>
 *
 * <p>Objects of this class never change. Each {@code with} method returns a new one.
 *
 * @param gravityMetersPerSecondSquared gravity along the vertical axis, negative for down
 * @param substepSeconds length of one physics step, from 0.00001 to 0.02
 * @param deterministicSeed seed passed to the kernel
 * @param maxBodies number of moving bodies to reserve memory for
 * @param maxActuators number of actuators to reserve memory for
 * @param workerThreads solver threads: {@code 0} chooses from the scene size and the host CPU,
 *     {@code 1} runs on the calling thread only, and larger values set the size of the MuJoCo
 *     worker pool (at most {@value #MAX_WORKER_THREADS})
 */
public record PhysicsKernelConfig(
    double gravityMetersPerSecondSquared,
    double substepSeconds,
    long deterministicSeed,
    int maxBodies,
    int maxActuators,
    int workerThreads) {

  /** Gravity on Earth along the vertical axis (m/s^2). */
  public static final double STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED = -9.80665;

  /** Default length of one physics step (1 kHz). */
  public static final double DEFAULT_SUBSTEP_SECONDS = 0.001;

  /** Worker thread setting that lets the native kernel choose. */
  public static final int AUTOMATIC_WORKER_THREADS = 0;

  /** Largest accepted worker thread count. */
  public static final int MAX_WORKER_THREADS = 64;

  /** Checks all values. */
  public PhysicsKernelConfig {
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
    if (workerThreads < AUTOMATIC_WORKER_THREADS || workerThreads > MAX_WORKER_THREADS) {
      throw new IllegalArgumentException(
          "workerThreads must be in [0, " + MAX_WORKER_THREADS + "]");
    }
  }

  /** Creates the defaults: Earth gravity, 1 kHz, 256 bodies, 128 actuators, automatic threads. */
  public PhysicsKernelConfig() {
    this(
        STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED,
        DEFAULT_SUBSTEP_SECONDS,
        1L,
        256,
        128,
        AUTOMATIC_WORKER_THREADS);
  }

  /**
   * Changes the gravity.
   *
   * @param gravity acceleration along the vertical axis in m/s^2, negative for down
   * @return changed copy
   */
  public PhysicsKernelConfig withGravityMetersPerSecondSquared(final double gravity) {
    return new PhysicsKernelConfig(
        gravity, substepSeconds, deterministicSeed, maxBodies, maxActuators, workerThreads);
  }

  /**
   * Changes the length of one physics step.
   *
   * @param seconds step length, from 0.00001 to 0.02
   * @return changed copy
   */
  public PhysicsKernelConfig withSubstepSeconds(final double seconds) {
    return new PhysicsKernelConfig(
        gravityMetersPerSecondSquared,
        seconds,
        deterministicSeed,
        maxBodies,
        maxActuators,
        workerThreads);
  }

  /**
   * Changes the seed.
   *
   * @param seed any number
   * @return changed copy
   */
  public PhysicsKernelConfig withDeterministicSeed(final long seed) {
    return new PhysicsKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        seed,
        maxBodies,
        maxActuators,
        workerThreads);
  }

  /**
   * Changes the number of moving bodies to reserve memory for.
   *
   * @param capacity largest number of bodies, above zero
   * @return changed copy
   */
  public PhysicsKernelConfig withMaxBodies(final int capacity) {
    return new PhysicsKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        capacity,
        maxActuators,
        workerThreads);
  }

  /**
   * Changes the number of actuators to reserve memory for.
   *
   * @param capacity largest number of actuators, zero or more
   * @return changed copy
   */
  public PhysicsKernelConfig withMaxActuators(final int capacity) {
    return new PhysicsKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        maxBodies,
        capacity,
        workerThreads);
  }

  /**
   * Changes the number of solver threads.
   *
   * @param threads {@code 0} for automatic, {@code 1} for the calling thread only, or the size of
   *     the MuJoCo worker pool
   * @return changed copy
   */
  public PhysicsKernelConfig withWorkerThreads(final int threads) {
    return new PhysicsKernelConfig(
        gravityMetersPerSecondSquared,
        substepSeconds,
        deterministicSeed,
        maxBodies,
        maxActuators,
        threads);
  }
}
