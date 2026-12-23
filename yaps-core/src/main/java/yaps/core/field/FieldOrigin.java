// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

/**
 * Where field coordinates start. X points from the blue to the red alliance wall in both cases.
 *
 * <p>Pick the one that matches the field you selected in AdvantageScope. If your robot appears half
 * a field away, it is the other one.
 */
public enum FieldOrigin {
  /** The right-hand corner of the blue alliance wall, as in WPILib odometry. */
  BLUE,

  /** The center of the field. */
  CENTER
}
