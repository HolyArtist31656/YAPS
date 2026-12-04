// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import java.util.Objects;

/** 3D raycast time-of-flight rangefinder model (CANrange / LiDAR) using slab AABB intersection. */
public final class RaycastTimeOfFlightModel {

  private final double minRangeMeters;
  private final double maxRangeMeters;

  /**
   * Axis-aligned 3D obstacle bounding box in world coordinates.
   *
   * @param minX minimum X bound in meters
   * @param minY minimum Y bound in meters
   * @param minZ minimum Z bound in meters
   * @param maxX maximum X bound in meters
   * @param maxY maximum Y bound in meters
   * @param maxZ maximum Z bound in meters
   */
  public record AxisAlignedBox(
      double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {

    /** Validates that box min bounds do not exceed max bounds. */
    public AxisAlignedBox {
      if (minX > maxX || minY > maxY || minZ > maxZ) {
        throw new IllegalArgumentException("AxisAlignedBox min bounds must be <= max bounds");
      }
    }
  }

  /**
   * Result of a 3D time-of-flight raycast query.
   *
   * @param distanceMeters measured range in meters (or {@code maxRangeMeters} on miss)
   * @param targetDetected whether a valid hit occurred within {@code [minRange, maxRange]}
   * @param signalStrength normalized inverse-square return strength in {@code [0, 1]}
   */
  public record RangeMeasurement(
      double distanceMeters, boolean targetDetected, double signalStrength) {}

  /**
   * Creates a time-of-flight sensor model with operating range limits.
   *
   * @param minRangeMeters minimum detectable range in meters
   * @param maxRangeMeters maximum detectable range in meters
   */
  public RaycastTimeOfFlightModel(final double minRangeMeters, final double maxRangeMeters) {
    if (!Double.isFinite(minRangeMeters)
        || !Double.isFinite(maxRangeMeters)
        || minRangeMeters < 0.0
        || maxRangeMeters <= minRangeMeters) {
      throw new IllegalArgumentException("Range bounds must satisfy 0 <= minRange < maxRange");
    }
    this.minRangeMeters = minRangeMeters;
    this.maxRangeMeters = maxRangeMeters;
  }

  /**
   * Casts a 3D ray against an axis-aligned bounding box and returns range and signal strength.
   *
   * @param originX ray origin X in meters
   * @param originY ray origin Y in meters
   * @param originZ ray origin Z in meters
   * @param dirX ray direction X (normalized internally)
   * @param dirY ray direction Y (normalized internally)
   * @param dirZ ray direction Z (normalized internally)
   * @param box axis-aligned target obstacle
   * @return time-of-flight range measurement
   */
  public RangeMeasurement castAgainstBox(
      final double originX,
      final double originY,
      final double originZ,
      final double dirX,
      final double dirY,
      final double dirZ,
      final AxisAlignedBox box) {
    Objects.requireNonNull(box, "box must not be null");
    double len = Math.sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);
    if (!Double.isFinite(len) || len <= 1.0e-12) {
      throw new IllegalArgumentException("Ray direction must be finite and non-zero");
    }
    double dx = dirX / len;
    double dy = dirY / len;
    double dz = dirZ / len;

    double tMin = 0.0;
    double tMax = maxRangeMeters;

    double[] xRange = slabInterval(originX, dx, box.minX(), box.maxX());
    double[] yRange = slabInterval(originY, dy, box.minY(), box.maxY());
    double[] zRange = slabInterval(originZ, dz, box.minZ(), box.maxZ());

    tMin = Math.max(tMin, Math.max(xRange[0], Math.max(yRange[0], zRange[0])));
    tMax = Math.min(tMax, Math.min(xRange[1], Math.min(yRange[1], zRange[1])));

    if (tMax < tMin || tMin < minRangeMeters || tMin > maxRangeMeters) {
      return new RangeMeasurement(maxRangeMeters, false, 0.0);
    }

    double strength = 1.0 / (1.0 + tMin * tMin);
    return new RangeMeasurement(tMin, true, strength);
  }

  private static double[] slabInterval(
      final double origin, final double dir, final double minBound, final double maxBound) {
    if (Math.abs(dir) < 1.0e-12) {
      if (origin < minBound || origin > maxBound) {
        return new double[] {Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
      }
      return new double[] {Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY};
    }
    double t1 = (minBound - origin) / dir;
    double t2 = (maxBound - origin) / dir;
    return t1 <= t2 ? new double[] {t1, t2} : new double[] {t2, t1};
  }
}
