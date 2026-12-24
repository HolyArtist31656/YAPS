// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.field.FieldOrigin;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Converts what robot code passes to a {@link SimWorld} to the blue origin of the engine. {@link
 * YapsWorld#fromBlueOrigin} is the way back.
 *
 * @param origin origin that robot code uses
 * @param originX X of that origin, seen from the blue origin
 * @param originY Y of that origin, seen from the blue origin
 * @param axisSign 1 if X and Y point the same way as from the blue origin, -1 if they are turned by
 *     180 degrees
 */
record FieldFrame(FieldOrigin origin, double originX, double originY, double axisSign) {

  static FieldFrame of(
      final FieldOrigin origin, final double fieldLengthMeters, final double fieldWidthMeters) {
    double middleX = 0.5 * fieldLengthMeters;
    double middleY = 0.5 * fieldWidthMeters;
    return switch (origin) {
      case BLUE -> new FieldFrame(origin, 0.0, 0.0, 1.0);
      case CENTER -> new FieldFrame(origin, middleX, middleY, 1.0);
      case CENTER_RED -> new FieldFrame(origin, middleX, middleY, -1.0);
    };
  }

  double toBlueX(final double x) {
    return originX + axisSign * x;
  }

  double toBlueY(final double y) {
    return originY + axisSign * y;
  }

  /** Converts the X or Y component of a velocity or a spin, which has a direction but no place. */
  double toBlueDirection(final double component) {
    return axisSign * component;
  }

  double toBlueYaw(final double yawRad) {
    return axisSign < 0.0 ? yawRad + Math.PI : yawRad;
  }

  TelemetryPose toBlue(final Pose3d pose) {
    Quaternion q = pose.getRotation().getQuaternion();
    double x = toBlueX(pose.getX());
    double y = toBlueY(pose.getY());
    // A half turn about Z is the quaternion (0, 0, 0, 1), multiplied from the left.
    return axisSign < 0.0
        ? new TelemetryPose(x, y, pose.getZ(), -q.getZ(), -q.getY(), q.getX(), q.getW())
        : new TelemetryPose(x, y, pose.getZ(), q.getW(), q.getX(), q.getY(), q.getZ());
  }

  ProjectileFlightState toBlue(final ProjectileFlightState state) {
    AerodynamicVector position = state.positionMeters();
    return new ProjectileFlightState(
        new AerodynamicVector(toBlueX(position.x()), toBlueY(position.y()), position.z()),
        toBlueDirection(state.velocityMetersPerSecond()),
        toBlueDirection(state.angularVelocityRadPerSec()));
  }

  private AerodynamicVector toBlueDirection(final AerodynamicVector vector) {
    return new AerodynamicVector(
        toBlueDirection(vector.x()), toBlueDirection(vector.y()), vector.z());
  }
}
