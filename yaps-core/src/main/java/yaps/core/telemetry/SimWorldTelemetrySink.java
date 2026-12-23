// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.telemetry;

import yaps.core.runtime.SimWorld;

/**
 * Receives a world every time {@link SimWorld#updateTelemetry()} runs.
 *
 * <p>Read what you need from the world and send it anywhere: a log, a test, or a dashboard. Attach
 * it with {@link yaps.core.runtime.SimWorldConfig#withTelemetrySink}. The world closes the sink
 * when it is closed itself.
 */
@FunctionalInterface
public interface SimWorldTelemetrySink extends AutoCloseable {

  /**
   * Publishes the current state of a world.
   *
   * @param world world to read from
   */
  void publish(SimWorld world);

  /**
   * Returns whether this sink changes the world while it runs, for example with values typed into a
   * dashboard. {@link yaps.core.runtime.SimWorldConfig#withDeterminismLock} refuses such a sink.
   *
   * @return {@code false} by default
   */
  default boolean isLiveTuning() {
    return false;
  }

  /** Releases publishers and files. Does nothing by default. */
  @Override
  default void close() {}
}
