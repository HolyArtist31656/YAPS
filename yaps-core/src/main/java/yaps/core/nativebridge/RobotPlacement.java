// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * Where a robot starts in an arena, and where its wheels touch the floor.
 *
 * @param namePrefix put in front of every body, joint and actuator name of the robot
 * @param xMeters world X position of the robot's origin in meters
 * @param yMeters world Y position of the robot's origin in meters
 * @param zMeters world Z position of the robot's origin in meters
 * @param wheelOffsetMeters distance of the wheel centers from the origin along both X and Y
 * @param wheelRadiusMeters wheel radius in meters
 */
public record RobotPlacement(
    String namePrefix,
    double xMeters,
    double yMeters,
    double zMeters,
    double wheelOffsetMeters,
    double wheelRadiusMeters) {}
