// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * The part of the field that a robot is deepest inside.
 *
 * @param geomName MJCF name of the geom, or an empty string if it has none
 * @param bodyName MJCF name of the body it belongs to, or an empty string if it cannot move
 * @param depthMeters how deep the robot is inside it
 */
public record GeomOverlap(String geomName, String bodyName, double depthMeters) {}
