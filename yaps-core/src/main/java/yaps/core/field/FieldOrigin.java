// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

/**
 * Where field coordinates start, and which way X and Y point. Z always points up.
 *
 * <p>With {@link #BLUE} and {@link #CENTER}, X points from the blue to the red alliance wall. With
 * {@link #CENTER_RED}, X points from the red to the blue alliance wall.
 *
 * <p>Pick the one that matches the <b>Coordinate System</b> setting of AdvantageScope: {@link
 * #BLUE} for Blue Wall, {@link #CENTER_RED} for Center/Red. {@link #CENTER} matches neither.
 */
public enum FieldOrigin {
  /**
   * The right-hand corner of the blue alliance wall, as in WPILib odometry up to 2026. Field packs
   * and obstacles are always measured from here.
   */
  BLUE,

  /**
   * The center of the field with X toward the red wall. This moves {@link #BLUE} without turning
   * it, so it is not Center/Red in AdvantageScope. For that, use {@link #CENTER_RED}, which is
   * turned by 180 degrees.
   */
  CENTER,

  /**
   * The center of the field with X toward the blue wall: WPILib 2027 and AdvantageScope Center/Red.
   * This is the default of a world.
   */
  CENTER_RED
}
