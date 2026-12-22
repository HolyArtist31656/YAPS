// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.sensors.AdvantageScopePoseBridge;

/** Mutable world-frame pose and velocity of one robot body, reused on every physics step. */
final class ChassisState {

  double x;
  double y;
  double z;
  double qw = 1.0;
  double qx;
  double qy;
  double qz;
  double vx;
  double vy;
  double vz;
  double wx;
  double wy;
  double wz;

  /** Loads a state in the order of {@link NativePhysicsBridge#copyBodyState}. */
  void load(final double[] state) {
    x = state[0];
    y = state[1];
    z = state[2];
    qw = state[3];
    qx = state[4];
    qy = state[5];
    qz = state[6];
    vx = state[7];
    vy = state[8];
    vz = state[9];
    wx = state[10];
    wy = state[11];
    wz = state[12];
  }

  void setLevelPose(
      final double xMeters, final double yMeters, final double zMeters, final double yawRad) {
    x = xMeters;
    y = yMeters;
    z = zMeters;
    qw = Math.cos(0.5 * yawRad);
    qx = 0.0;
    qy = 0.0;
    qz = Math.sin(0.5 * yawRad);
  }

  void stop() {
    vx = 0.0;
    vy = 0.0;
    vz = 0.0;
    wx = 0.0;
    wy = 0.0;
    wz = 0.0;
  }

  /** Returns the world Z component of the body up axis: 1 when level, 0 when on its side. */
  double upZ() {
    return 1.0 - 2.0 * (qx * qx + qy * qy);
  }

  AdvantageScopePoseBridge.TelemetryPose pose() {
    return new AdvantageScopePoseBridge.TelemetryPose(x, y, z, qw, qx, qy, qz);
  }
}
