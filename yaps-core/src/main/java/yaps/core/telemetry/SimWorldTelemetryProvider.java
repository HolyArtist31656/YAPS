// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.telemetry;

import org.wpilib.units.measure.Time;
import yaps.core.field.FieldOrigin;

/**
 * Creates the sink behind {@link yaps.core.runtime.SimWorldConfig#withTelemetry}.
 *
 * <p>{@code yaps-core} knows nothing about NetworkTables. It finds a provider with {@link
 * java.util.ServiceLoader}, and {@code yaps-adapters} contains the one for NetworkTables.
 */
public interface SimWorldTelemetryProvider {

  /**
   * Creates a sink for one world.
   *
   * @param tableName name of the table to publish under
   * @param verbosity how much to publish
   * @param fieldOrigin origin of the published poses
   * @param gamePiecePeriod shortest simulated time between two updates of the game piece poses
   * @return new sink
   */
  SimWorldTelemetrySink create(
      String tableName,
      TelemetryVerbosity verbosity,
      FieldOrigin fieldOrigin,
      Time gamePiecePeriod);
}
