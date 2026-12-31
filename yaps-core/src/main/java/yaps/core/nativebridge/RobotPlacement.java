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
 * @param wheelOffsetXMeters distance of the wheel centers from the origin along X
 * @param wheelOffsetYMeters distance of the wheel centers from the origin along Y
 * @param wheelRadiusMeters wheel radius in meters
 * @param middleWheelDropMeters how much lower a middle pair of wheels is, or {@link
 *     #NO_MIDDLE_WHEELS}
 */
public record RobotPlacement(
    String namePrefix,
    double xMeters,
    double yMeters,
    double zMeters,
    double wheelOffsetXMeters,
    double wheelOffsetYMeters,
    double wheelRadiusMeters,
    double middleWheelDropMeters) {

  /** For a robot that only has wheels at its corners. */
  public static final double NO_MIDDLE_WHEELS = -1.0;
}
