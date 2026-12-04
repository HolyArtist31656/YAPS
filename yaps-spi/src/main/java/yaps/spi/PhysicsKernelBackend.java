// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Contract for an isolated, deterministic 3D physics kernel backend.
 *
 * <p>Implementations (such as the primary MuJoCo backend bridged via Java 25 FFM) must execute
 * synchronously on the caller's thread with zero per-step heap allocations and fail closed on
 * non-finite inputs.
 */
public interface PhysicsKernelBackend extends AutoCloseable {

  /**
   * Returns the permanent, descriptive identifier of this physics backend (for example, {@code
   * "mujoco"}).
   *
   * @return non-empty backend identifier
   */
  String backendName();

  /**
   * Advances the physics world synchronously by {@code stepSeconds} using the configured internal
   * fixed substep interval.
   *
   * @param stepSeconds total elapsed simulation duration in seconds (must be finite and positive)
   */
  void step(double stepSeconds);

  /**
   * Returns the cumulative number of fixed internal substeps executed since world creation.
   *
   * @return total executed substeps
   */
  long totalSubstepsExecuted();

  /** Releases all native arenas and world handles owned by this backend. */
  @Override
  void close();
}
