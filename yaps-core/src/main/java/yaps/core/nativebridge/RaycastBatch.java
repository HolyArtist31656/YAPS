// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import java.lang.foreign.Arena;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemoryLayout.PathElement;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.StructLayout;
import java.lang.foreign.ValueLayout;
import java.util.Objects;

/**
 * A fixed number of rays that {@link NativePhysicsBridge#castRays} casts with one native call, for
 * simulated beam breaks, range finders and LiDARs.
 *
 * <p>Create it once with {@link NativePhysicsBridge#createRaycastBatch}. In every loop, call {@link
 * #setRay} for each ray whose sensor moved, cast, and read the results. None of this allocates
 * memory. The batch lives as long as its bridge, and only works on the bridge's thread.
 *
 * <p>All coordinates are world coordinates, in meters. By default a ray can hit every geom. It
 * passes through flexes, and through geoms whose color or material has an alpha of 0.
 */
public final class RaycastBatch {

  /** Lets a ray hit all six MJCF geom groups. */
  public static final int ALL_GEOM_GROUPS = 0x3F;

  /** Layout of {@code YapsRaycastRequest}. */
  static final StructLayout REQUEST_LAYOUT =
      MemoryLayout.structLayout(
          MemoryLayout.sequenceLayout(3L, ValueLayout.JAVA_DOUBLE).withName("origin"),
          MemoryLayout.sequenceLayout(3L, ValueLayout.JAVA_DOUBLE).withName("direction"),
          ValueLayout.JAVA_DOUBLE.withName("max_distance_m"),
          ValueLayout.JAVA_INT.withName("exclude_body_id"),
          ValueLayout.JAVA_INT.withName("flags"));

  /** Layout of {@code YapsRaycastHit}. */
  static final StructLayout HIT_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_DOUBLE.withName("hit_distance_m"),
          MemoryLayout.sequenceLayout(3L, ValueLayout.JAVA_DOUBLE).withName("normal"),
          ValueLayout.JAVA_INT.withName("hit_geom_id"),
          ValueLayout.JAVA_INT.withName("hit_body_id"));

  /** Mirrors {@code YAPS_RAYCAST_HIT_STATIC}. */
  private static final int HIT_STATIC = 0x80000000;

  private static final long REQUEST_STRIDE = REQUEST_LAYOUT.byteSize();
  private static final long ORIGIN = offsetIn(REQUEST_LAYOUT, "origin");
  private static final long DIRECTION = offsetIn(REQUEST_LAYOUT, "direction");
  private static final long MAX_DISTANCE = offsetIn(REQUEST_LAYOUT, "max_distance_m");
  private static final long EXCLUDE_BODY = offsetIn(REQUEST_LAYOUT, "exclude_body_id");
  private static final long FLAGS = offsetIn(REQUEST_LAYOUT, "flags");

  private static final long HIT_STRIDE = HIT_LAYOUT.byteSize();
  private static final long DISTANCE = offsetIn(HIT_LAYOUT, "hit_distance_m");
  private static final long NORMAL = offsetIn(HIT_LAYOUT, "normal");
  private static final long GEOM = offsetIn(HIT_LAYOUT, "hit_geom_id");
  private static final long BODY = offsetIn(HIT_LAYOUT, "hit_body_id");

  private final int rayCount;
  private final MemorySegment requests;
  private final MemorySegment hits;

  RaycastBatch(final Arena arena, final int rayCount) {
    if (rayCount < 1) {
      throw new IllegalArgumentException("rayCount must be at least 1, but was " + rayCount);
    }
    this.rayCount = rayCount;
    this.requests = arena.allocate(REQUEST_LAYOUT, rayCount);
    this.hits = arena.allocate(HIT_LAYOUT, rayCount);
    for (int i = 0; i < rayCount; i++) {
      setFilter(i, -1, ALL_GEOM_GROUPS, true);
      hits.set(ValueLayout.JAVA_DOUBLE, hit(i) + DISTANCE, -1.0);
      hits.set(ValueLayout.JAVA_INT, hit(i) + GEOM, -1);
      hits.set(ValueLayout.JAVA_INT, hit(i) + BODY, -1);
    }
  }

  private static long offsetIn(final StructLayout layout, final String field) {
    return layout.byteOffset(PathElement.groupElement(field));
  }

  /**
   * Returns how many rays the batch holds.
   *
   * @return number of rays
   */
  public int rayCount() {
    return rayCount;
  }

  /**
   * Places a ray. Every ray must be placed once before the first cast.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @param originX X of the start point in meters
   * @param originY Y of the start point in meters
   * @param originZ Z of the start point in meters
   * @param directionX X of the direction, which can have any length above 1e-9
   * @param directionY Y of the direction
   * @param directionZ Z of the direction
   * @param maxDistanceMeters range, finite and positive; anything farther away is a miss
   */
  public void setRay(
      final int index,
      final double originX,
      final double originY,
      final double originZ,
      final double directionX,
      final double directionY,
      final double directionZ,
      final double maxDistanceMeters) {
    final long ray = request(index);
    setVector(ray + ORIGIN, originX, originY, originZ);
    setVector(ray + DIRECTION, directionX, directionY, directionZ);
    requests.set(ValueLayout.JAVA_DOUBLE, ray + MAX_DISTANCE, maxDistanceMeters);
  }

  /**
   * Selects what a ray can hit. It stays until the next call for the same ray.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @param excludeBodyIndex index in {@link NativePhysicsBridge#bodyNames()} of a body that the ray
   *     passes through, such as the one that carries the sensor, or -1 for none. Bodies attached to
   *     it still count.
   * @param geomGroups bit {@code n} lets the ray hit the MJCF geom group {@code n}, from 0 to 5
   * @param hitStatic whether the ray can hit what cannot move, such as walls and the carpet
   */
  public void setFilter(
      final int index, final int excludeBodyIndex, final int geomGroups, final boolean hitStatic) {
    if (excludeBodyIndex < -1 || excludeBodyIndex == Integer.MAX_VALUE) {
      throw new IllegalArgumentException("No body with index " + excludeBodyIndex);
    }
    if (geomGroups == 0 || (geomGroups & ~ALL_GEOM_GROUPS) != 0) {
      throw new IllegalArgumentException(
          "geomGroups needs at least one of the bits 0 to 5 and no other, but was " + geomGroups);
    }
    final long ray = request(index);
    // MuJoCo body 0 is the static world, so body ids are one higher than body indices.
    requests.set(
        ValueLayout.JAVA_INT, ray + EXCLUDE_BODY, excludeBodyIndex < 0 ? -1 : excludeBodyIndex + 1);
    requests.set(ValueLayout.JAVA_INT, ray + FLAGS, geomGroups | (hitStatic ? HIT_STATIC : 0));
  }

  /**
   * Returns whether a ray hit something within its range in the latest cast.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return {@code true} for a hit
   */
  public boolean hasHit(final int index) {
    return hitGeomId(index) >= 0;
  }

  /**
   * Returns the distance from the start point of a ray to what it hit first. A ray that starts
   * inside a geom hits its far side.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return distance in meters, or -1 for a miss
   */
  public double distanceMeters(final int index) {
    return hits.get(ValueLayout.JAVA_DOUBLE, hit(index) + DISTANCE);
  }

  /**
   * Returns the geom that a ray hit. {@link NativePhysicsBridge#geomName} returns its name.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return MuJoCo geom id, or -1 for a miss
   */
  public int hitGeomId(final int index) {
    return hits.get(ValueLayout.JAVA_INT, hit(index) + GEOM);
  }

  /**
   * Returns the body that a ray hit.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return index in {@link NativePhysicsBridge#bodyNames()}, or -1 for the static world and for a
   *     miss, which {@link #hasHit} tells apart
   */
  public int hitBodyIndex(final int index) {
    return Math.max(hits.get(ValueLayout.JAVA_INT, hit(index) + BODY) - 1, -1);
  }

  /**
   * Returns the X component of the unit surface normal where a ray hit.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return component in world axes, or 0 for a miss
   */
  public double normalX(final int index) {
    return hits.get(ValueLayout.JAVA_DOUBLE, hit(index) + NORMAL);
  }

  /**
   * Returns the Y component of the unit surface normal where a ray hit.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return component in world axes, or 0 for a miss
   */
  public double normalY(final int index) {
    return hits.get(ValueLayout.JAVA_DOUBLE, hit(index) + NORMAL + Double.BYTES);
  }

  /**
   * Returns the Z component of the unit surface normal where a ray hit.
   *
   * @param index ray index in {@code [0, rayCount())}
   * @return component in world axes, or 0 for a miss
   */
  public double normalZ(final int index) {
    return hits.get(ValueLayout.JAVA_DOUBLE, hit(index) + NORMAL + 2L * Double.BYTES);
  }

  MemorySegment requestSegment() {
    return requests;
  }

  MemorySegment hitSegment() {
    return hits;
  }

  private void setVector(final long offset, final double x, final double y, final double z) {
    requests.set(ValueLayout.JAVA_DOUBLE, offset, x);
    requests.set(ValueLayout.JAVA_DOUBLE, offset + Double.BYTES, y);
    requests.set(ValueLayout.JAVA_DOUBLE, offset + 2L * Double.BYTES, z);
  }

  private long request(final int index) {
    return Objects.checkIndex(index, rayCount) * REQUEST_STRIDE;
  }

  private long hit(final int index) {
    return Objects.checkIndex(index, rayCount) * HIT_STRIDE;
  }
}
