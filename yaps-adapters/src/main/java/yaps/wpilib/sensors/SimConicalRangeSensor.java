// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib.sensors;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RaycastBatch;

/**
 * A simulated range finder with a cone of view, such as a CANrange. It reports the distance to the
 * nearest thing that one of its rays hits.
 *
 * <p>One ray runs along its own +X axis. The others form rings around it, out to the edge of the
 * cone, and all are cast with one native call. Something small enough to fit between two rays is
 * not seen. More rings see smaller things and cost more time.
 *
 * <p>The sensor looks through the geoms of the body that carries it. Load the scene before you
 * create the sensor, and create it again after you load another one.
 */
public final class SimConicalRangeSensor {

  /** Number of rings without the {@code rings} parameter, which gives 37 rays. */
  public static final int DEFAULT_RINGS = 3;

  private static final int MAX_RINGS = 32;
  private static final int RAYS_IN_FIRST_RING = 6;

  private final BodyMountedRays rays;
  private final double maxRangeMeters;
  private double distanceMeters;
  private boolean targetDetected;

  /**
   * Mounts a range finder with {@link #DEFAULT_RINGS} rings on a body.
   *
   * @param bridge bridge with a loaded scene
   * @param bodyName name of the body that carries the sensor
   * @param bodyToSensor place of the sensor in the frame of the body; it looks along its +X axis
   * @param fieldOfView full angle of the cone, from 0 to less than 180 degrees
   * @param maxRange farthest distance that it can measure
   * @throws IllegalArgumentException if there is no such body, or if a value is out of range
   */
  public SimConicalRangeSensor(
      final NativePhysicsBridge bridge,
      final String bodyName,
      final Transform3d bodyToSensor,
      final Angle fieldOfView,
      final Distance maxRange) {
    this(bridge, bodyName, bodyToSensor, fieldOfView, maxRange, DEFAULT_RINGS);
  }

  /**
   * Mounts a range finder on a body.
   *
   * @param bridge bridge with a loaded scene
   * @param bodyName name of the body that carries the sensor
   * @param bodyToSensor place of the sensor in the frame of the body; it looks along its +X axis
   * @param fieldOfView full angle of the cone, from 0 to less than 180 degrees
   * @param maxRange farthest distance that it can measure
   * @param rings number of rings around the middle ray, from 0 to 32; ring {@code k} has {@code 6k}
   *     rays
   * @throws IllegalArgumentException if there is no such body, or if a value is out of range
   */
  public SimConicalRangeSensor(
      final NativePhysicsBridge bridge,
      final String bodyName,
      final Transform3d bodyToSensor,
      final Angle fieldOfView,
      final Distance maxRange,
      final int rings) {
    this.maxRangeMeters = maxRange.in(Meters);
    this.distanceMeters = maxRangeMeters;
    this.rays =
        new BodyMountedRays(
            bridge,
            bodyName,
            bodyToSensor.getTranslation(),
            bodyToSensor.getRotation(),
            coneDirections(fieldOfView.in(Radians), rings),
            maxRangeMeters);
  }

  /** Returns unit vectors that fill a cone around +X, starting with the axis itself. */
  static Translation3d[] coneDirections(final double fieldOfViewRad, final int rings) {
    if (!(fieldOfViewRad >= 0.0 && fieldOfViewRad < Math.PI)) {
      throw new IllegalArgumentException(
          "The field of view must be from 0 to less than 180 degrees, but is "
              + Math.toDegrees(fieldOfViewRad));
    }
    if (rings < 0 || rings > MAX_RINGS) {
      throw new IllegalArgumentException(
          "The number of rings must be from 0 to " + MAX_RINGS + ", but is " + rings);
    }
    Translation3d[] directions =
        new Translation3d[1 + RAYS_IN_FIRST_RING * rings * (rings + 1) / 2];
    directions[0] = new Translation3d(1.0, 0.0, 0.0);
    int next = 1;
    for (int ring = 1; ring <= rings; ring++) {
      double offAxis = 0.5 * fieldOfViewRad * ring / rings;
      int raysInRing = RAYS_IN_FIRST_RING * ring;
      for (int i = 0; i < raysInRing; i++) {
        double around = 2.0 * Math.PI * i / raysInRing;
        directions[next++] =
            new Translation3d(
                Math.cos(offAxis),
                Math.sin(offAxis) * Math.cos(around),
                Math.sin(offAxis) * Math.sin(around));
      }
    }
    return directions;
  }

  /** Measures again. Call it after every step in which you read the sensor. */
  public void update() {
    RaycastBatch hits = rays.cast();
    double nearest = maxRangeMeters;
    boolean found = false;
    for (int i = 0; i < hits.rayCount(); i++) {
      if (hits.hasHit(i)) {
        found = true;
        nearest = Math.min(nearest, hits.distanceMeters(i));
      }
    }
    distanceMeters = nearest;
    targetDetected = found;
  }

  /**
   * Returns the distance measured at the last {@link #update}, along the ray that hit first.
   *
   * @return distance in meters, or the maximum range if nothing was in view or before the first
   *     update
   */
  public double getDistanceMeters() {
    return distanceMeters;
  }

  /**
   * Returns whether something was in view at the last {@link #update}.
   *
   * @return {@code true} if the distance belongs to a target
   */
  public boolean isTargetDetected() {
    return targetDetected;
  }
}
