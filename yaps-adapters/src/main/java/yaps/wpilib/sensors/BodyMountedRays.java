// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib.sensors;

import java.util.Objects;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RaycastBatch;

/**
 * Rays that start at one point of a body, move with it and pass through it. All are cast with one
 * native call and without heap allocation.
 */
final class BodyMountedRays {

  private final NativePhysicsBridge bridge;
  private final RaycastBatch batch;
  private final int bodyIndex;
  private final double rangeMeters;

  /** Start point and then one unit direction per ray, as XYZ in the frame of the body. */
  private final double[] local;

  private final double[] bodyState = new double[NativePhysicsBridge.BODY_STATE_VALUES];
  private final double[] rotated = new double[3];

  /**
   * Mounts rays on a body.
   *
   * @param bridge bridge with a loaded scene
   * @param bodyName body that carries the sensor
   * @param origin start point of the rays in the frame of the body
   * @param rotation turns the directions into the frame of the body
   * @param directions unit vectors
   * @param rangeMeters length of the rays
   */
  BodyMountedRays(
      final NativePhysicsBridge bridge,
      final String bodyName,
      final Translation3d origin,
      final Rotation3d rotation,
      final Translation3d[] directions,
      final double rangeMeters) {
    this.bridge = Objects.requireNonNull(bridge, "bridge must not be null");
    Objects.requireNonNull(origin, "origin must not be null");
    Objects.requireNonNull(rotation, "rotation must not be null");
    if (!(rangeMeters > 0.0) || !Double.isFinite(rangeMeters)) {
      throw new IllegalArgumentException(
          "The range must be finite and above 0 m, but is " + rangeMeters);
    }
    this.local = new double[3 + 3 * directions.length];
    store(0, origin);
    for (int i = 0; i < directions.length; i++) {
      store(3 + 3 * i, directions[i].rotateBy(rotation));
    }
    this.bodyIndex = requireBody(bridge, bodyName);
    this.rangeMeters = rangeMeters;
    this.batch = bridge.createRaycastBatch(directions.length);
    for (int i = 0; i < directions.length; i++) {
      batch.setFilter(i, bodyIndex, RaycastBatch.ALL_GEOM_GROUPS, true);
    }
  }

  /** Returns the index of a body, or throws if the loaded scene has none with this name. */
  static int requireBody(final NativePhysicsBridge bridge, final String bodyName) {
    Objects.requireNonNull(bodyName, "bodyName must not be null");
    int index = bridge.bodyNames().indexOf(bodyName);
    if (index < 0) {
      throw new IllegalArgumentException(
          "The loaded scene has no body '"
              + bodyName
              + "'. Load the MJCF with MuJoCo first. NativePhysicsBridge.bodyNames() lists all"
              + " names.");
    }
    return index;
  }

  /** Moves the rays to where the body is now and casts them. */
  RaycastBatch cast() {
    bridge.copyBodyState(bodyIndex, bodyState);
    rotate(0);
    double x = bodyState[0] + rotated[0];
    double y = bodyState[1] + rotated[1];
    double z = bodyState[2] + rotated[2];
    for (int i = 0; i < batch.rayCount(); i++) {
      rotate(3 + 3 * i);
      batch.setRay(i, x, y, z, rotated[0], rotated[1], rotated[2], rangeMeters);
    }
    bridge.castRays(batch);
    return batch;
  }

  /** Turns a local vector with the quaternion of the body: v + 2w(q x v) + 2q x (q x v). */
  private void rotate(final int offset) {
    double vx = local[offset];
    double vy = local[offset + 1];
    double vz = local[offset + 2];
    double w = bodyState[3];
    double qx = bodyState[4];
    double qy = bodyState[5];
    double qz = bodyState[6];
    double tx = 2.0 * (qy * vz - qz * vy);
    double ty = 2.0 * (qz * vx - qx * vz);
    double tz = 2.0 * (qx * vy - qy * vx);
    rotated[0] = vx + w * tx + qy * tz - qz * ty;
    rotated[1] = vy + w * ty + qz * tx - qx * tz;
    rotated[2] = vz + w * tz + qx * ty - qy * tx;
  }

  private void store(final int offset, final Translation3d vector) {
    if (!Double.isFinite(vector.getX() + vector.getY() + vector.getZ())) {
      throw new IllegalArgumentException("The sensor pose must be finite, but has " + vector);
    }
    local[offset] = vector.getX();
    local[offset + 1] = vector.getY();
    local[offset + 2] = vector.getZ();
  }
}
