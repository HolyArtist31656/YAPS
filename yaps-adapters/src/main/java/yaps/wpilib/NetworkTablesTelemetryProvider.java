// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import org.wpilib.units.measure.Time;
import yaps.core.field.FieldOrigin;
import yaps.core.telemetry.SimWorldTelemetryProvider;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Publishes to the default NetworkTables instance when a world is created with {@code
 * SimWorldConfig.withTelemetry(...)}. YAPS finds this class by itself, so you never create it.
 */
public final class NetworkTablesTelemetryProvider implements SimWorldTelemetryProvider {

  /** Called by {@link java.util.ServiceLoader}. */
  public NetworkTablesTelemetryProvider() {}

  @Override
  public SimWorldTelemetrySink create(
      final String tableName,
      final TelemetryVerbosity verbosity,
      final FieldOrigin fieldOrigin,
      final Time gamePiecePeriod) {
    return new SimWorldTelemetry(
        new SimWorldTelemetryConfig()
            .withTableName(tableName)
            .withTelemetryVerbosity(verbosity)
            .withFieldOrigin(fieldOrigin)
            .withGamePiecePeriod(gamePiecePeriod));
  }
}
