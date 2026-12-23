// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.telemetry;

/** How much a simulated world publishes. Each level includes the levels before it. */
public enum TelemetryVerbosity {
  /** Pose of your robot and the battery voltage. */
  LOW,

  /**
   * Adds all robots, moving parts of a custom robot, game pieces, battery current and the brownout
   * state.
   */
  MID,

  /** Adds flexing field panels, contacts, motor temperature and the IMU. */
  HIGH
}
