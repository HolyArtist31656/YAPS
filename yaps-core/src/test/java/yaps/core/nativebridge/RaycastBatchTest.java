// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.foreign.MemoryLayout.PathElement;
import java.lang.foreign.StructLayout;
import java.lang.management.ManagementFactory;
import java.util.Random;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

/**
 * Compares batch raycasts with distances worked out by hand and with an independent box formula.
 */
final class RaycastBatchTest {

  private static final double TOLERANCE = 1.0e-9;
  private static final int CASTS_PER_WINDOW = 400;
  private static final int MAX_WINDOWS = 60;

  /** Center XYZ, half size XYZ and turn about Z in degrees of every box in {@link #BOXES_MJCF}. */
  private static final double[][] BOXES = {
    {4.0, 0.0, 1.0, 0.05, 4.0, 1.0, 0.0},
    {-4.0, 0.0, 1.0, 0.05, 4.0, 1.0, 0.0},
    {2.0, 1.0, 0.5, 0.3, 0.2, 0.5, 30.0},
    {-1.0, -2.0, 0.8, 0.6, 0.1, 0.3, -50.0},
  };

  private static final String BOXES_MJCF =
      """
      <mujoco>
        <worldbody>
          <geom name="front_wall" type="box" pos="4 0 1" size="0.05 4 1"/>
          <geom name="back_wall" type="box" pos="-4 0 1" size="0.05 4 1"/>
          <geom name="turned" type="box" pos="2 1 0.5" size="0.3 0.2 0.5" euler="0 0 30"/>
          <body name="loose" pos="-1 -2 0.8" euler="0 0 -50">
            <freejoint/>
            <geom name="loose" type="box" size="0.6 0.1 0.3" mass="1"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  /** A robot with a sensor at its center, a piece in front of it and a wall behind the piece. */
  private static final String BEAM_MJCF =
      """
      <mujoco>
        <worldbody>
          <geom name="wall" type="box" pos="3 0 1" size="0.1 5 1"/>
          <body name="robot" pos="0 0 1">
            <freejoint/>
            <geom name="cover" type="box" size="0.4 0.4 0.1" mass="40" group="2"/>
            <geom name="bumper" type="box" size="0.45 0.45 0.05" mass="5" group="3"/>
          </body>
          <body name="piece" pos="1.5 0 1">
            <freejoint/>
            <geom name="piece" type="sphere" size="0.075" mass="0.2"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static NativePhysicsBridge openBridge(final String mjcf) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(), new PhysicsKernelConfig());
    bridge.loadMjcf(mjcf);
    return bridge;
  }

  private static long offset(final StructLayout layout, final String field) {
    return layout.byteOffset(PathElement.groupElement(field));
  }

  /** The numbers are those of the W7A-03 ABI audit. This test needs no native library. */
  @Test
  void layoutsMatchTheAuditedStructs() {
    StructLayout request = RaycastBatch.REQUEST_LAYOUT;
    StructLayout hit = RaycastBatch.HIT_LAYOUT;
    assertAll(
        () -> assertEquals(64L, request.byteSize()),
        () -> assertEquals(8L, request.byteAlignment()),
        () -> assertEquals(0L, offset(request, "origin")),
        () -> assertEquals(24L, offset(request, "direction")),
        () -> assertEquals(48L, offset(request, "max_distance_m")),
        () -> assertEquals(56L, offset(request, "exclude_body_id")),
        () -> assertEquals(60L, offset(request, "flags")),
        () -> assertEquals(40L, hit.byteSize()),
        () -> assertEquals(8L, hit.byteAlignment()),
        () -> assertEquals(0L, offset(hit, "hit_distance_m")),
        () -> assertEquals(8L, offset(hit, "normal")),
        () -> assertEquals(32L, offset(hit, "hit_geom_id")),
        () -> assertEquals(36L, offset(hit, "hit_body_id")));
  }

  @Test
  void obliqueRayMeasuresMetersWhateverTheLengthOfItsDirection() {
    try (NativePhysicsBridge bridge = openBridge(BOXES_MJCF)) {
      RaycastBatch batch = bridge.createRaycastBatch(3);
      // The near face is at x = 3.95, and cos of a 3-4-5 triangle is 0.8.
      batch.setRay(0, 0.0, 0.0, 1.5, 0.8, 0.6, 0.0, 10.0);
      batch.setRay(1, 0.0, 0.0, 1.5, 400.0, 300.0, 0.0, 10.0);
      batch.setRay(2, 0.0, 0.0, 1.5, 0.8, 0.6, 0.0, 4.9);
      bridge.castRays(batch);

      for (int i = 0; i < 2; i++) {
        assertEquals(3.95 / 0.8, batch.distanceMeters(i), TOLERANCE);
        assertEquals("front_wall", bridge.geomName(batch.hitGeomId(i)));
        assertEquals(-1, batch.hitBodyIndex(i));
        assertEquals(-1.0, batch.normalX(i), TOLERANCE);
        assertEquals(0.0, batch.normalY(i), TOLERANCE);
        assertEquals(0.0, batch.normalZ(i), TOLERANCE);
      }
      assertMiss(batch, 2);
    }
  }

  /** Distance, normal and geom of random rays, against a slab test written for this test. */
  @Test
  void randomRaysMatchTheAnalyticalBoxDistance() {
    final int rays = 4000;
    final Random random = new Random(42L);
    final double[][] placed = new double[rays][6];
    try (NativePhysicsBridge bridge = openBridge(BOXES_MJCF)) {
      RaycastBatch batch = bridge.createRaycastBatch(rays);
      for (int i = 0; i < rays; i++) {
        double[] ray = placed[i];
        ray[0] = random.nextDouble(-3.0, 3.0);
        ray[1] = random.nextDouble(-3.0, 3.0);
        ray[2] = random.nextDouble(0.1, 1.9);
        double[] target = BOXES[i % BOXES.length];
        for (int axis = 0; axis < 3; axis++) {
          // Aim near a box, so that all of them are hit often.
          ray[3 + axis] = target[axis] - ray[axis] + random.nextDouble(-0.7, 0.7);
        }
        batch.setRay(i, ray[0], ray[1], ray[2], ray[3], ray[4], ray[5], 20.0);
      }
      bridge.castRays(batch);

      int[] hitsPerBox = new int[BOXES.length];
      int misses = 0;
      for (int i = 0; i < rays; i++) {
        double[] expected = nearestBox(placed[i]);
        if (expected == null) {
          assertMiss(batch, i);
          misses++;
          continue;
        }
        int box = (int) expected[4];
        hitsPerBox[box]++;
        assertEquals(expected[0], batch.distanceMeters(i), TOLERANCE, "distance of ray " + i);
        assertEquals(box, batch.hitGeomId(i), "geom of ray " + i);
        assertEquals(box == 3 ? 0 : -1, batch.hitBodyIndex(i), "body of ray " + i);
        assertEquals(expected[1], batch.normalX(i), TOLERANCE, "normal X of ray " + i);
        assertEquals(expected[2], batch.normalY(i), TOLERANCE, "normal Y of ray " + i);
        assertEquals(expected[3], batch.normalZ(i), TOLERANCE, "normal Z of ray " + i);
      }
      for (int box = 0; box < BOXES.length; box++) {
        assertTrue(hitsPerBox[box] > 100, "too few hits on box " + box + ": " + hitsPerBox[box]);
      }
      assertTrue(misses > 100, "too few misses: " + misses);
    }
  }

  @Test
  void aRayGivesTheSameBitsAloneAndInAnyBatch() {
    try (NativePhysicsBridge first = openBridge(BOXES_MJCF);
        NativePhysicsBridge second = openBridge(BOXES_MJCF)) {
      final int rays = 90;
      RaycastBatch forward = first.createRaycastBatch(rays);
      RaycastBatch backward = second.createRaycastBatch(rays);
      RaycastBatch single = first.createRaycastBatch(1);
      for (int i = 0; i < rays; i++) {
        double angle = Math.toRadians(4.0 * i);
        forward.setRay(i, 0.1, 0.2, 0.9, Math.cos(angle), Math.sin(angle), 0.01, 20.0);
        backward.setRay(rays - 1 - i, 0.1, 0.2, 0.9, Math.cos(angle), Math.sin(angle), 0.01, 20.0);
      }
      first.castRays(forward);
      second.castRays(backward);
      for (int i = 0; i < rays; i++) {
        double angle = Math.toRadians(4.0 * i);
        single.setRay(0, 0.1, 0.2, 0.9, Math.cos(angle), Math.sin(angle), 0.01, 20.0);
        first.castRays(single);
        assertSameHit(forward, i, backward, rays - 1 - i);
        assertSameHit(forward, i, single, 0);
      }
    }
  }

  @Test
  void filtersSelectWhatABeamCanHit() {
    try (NativePhysicsBridge bridge = openBridge(BEAM_MJCF)) {
      final int robot = bridge.bodyNames().indexOf("robot");
      final int piece = bridge.bodyNames().indexOf("piece");
      RaycastBatch batch = bridge.createRaycastBatch(6);
      for (int i = 0; i < batch.rayCount(); i++) {
        batch.setRay(i, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 10.0);
      }
      batch.setFilter(1, -1, 1 << 3, true); // Only the bumper.
      batch.setFilter(2, robot, RaycastBatch.ALL_GEOM_GROUPS, true);
      batch.setFilter(3, piece, 1 << 0, true); // The wall is in group 0 as well.
      batch.setFilter(4, piece, 1 << 0, false);
      batch.setFilter(5, -1, 1 << 5, true); // An empty group.
      bridge.castRays(batch);

      assertHit(bridge, batch, 0, "cover", robot, 0.4);
      assertHit(bridge, batch, 1, "bumper", robot, 0.45);
      assertHit(bridge, batch, 2, "piece", piece, 1.5 - 0.075);
      assertHit(bridge, batch, 3, "wall", -1, 2.9);
      assertMiss(batch, 4);
      assertMiss(batch, 5);
    }
  }

  @Test
  void raysSeeTeleportedAndFallingBodies() {
    try (NativePhysicsBridge bridge = openBridge(BEAM_MJCF)) {
      final int robot = bridge.bodyNames().indexOf("robot");
      final int piece = bridge.bodyNames().indexOf("piece");
      RaycastBatch batch = bridge.createRaycastBatch(1);
      batch.setRay(0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 10.0);
      batch.setFilter(0, robot, RaycastBatch.ALL_GEOM_GROUPS, true);

      bridge.setBodyPose(piece, 2.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, true);
      bridge.castRays(batch);
      assertHit(bridge, batch, 0, "piece", piece, 2.0 - 0.075);

      // Straight down onto the piece, whose height the simulation reports.
      batch.setRay(0, 2.0, 0.0, 5.0, 0.0, 0.0, -1.0, 10.0);
      bridge.step(0.1);
      bridge.castRays(batch);
      double height = bridge.readBodySnapshot(piece).positionZMeters();
      assertTrue(height < 0.96, "the piece should have fallen: " + height);
      assertHit(bridge, batch, 0, "piece", piece, 5.0 - height - 0.075);
    }
  }

  @Test
  void invalidRaysAreRejectedAndKeepTheEarlierResults() {
    try (NativePhysicsBridge bridge = openBridge(BOXES_MJCF)) {
      RaycastBatch batch = bridge.createRaycastBatch(2);
      batch.setRay(0, 0.0, 0.0, 1.5, 1.0, 0.0, 0.0, 10.0);
      assertRejected(bridge, batch, "ray 1 has no direction");
      batch.setRay(1, 0.0, 0.0, 1.5, 1.0, 0.0, 0.0, 10.0);
      bridge.castRays(batch);

      batch.setRay(1, 0.0, Double.NaN, 1.5, 1.0, 0.0, 0.0, 10.0);
      assertRejected(bridge, batch, "ray 1 contains NaN or Inf");
      batch.setRay(1, 0.0, 0.0, 1.5, 1.0, 0.0, 0.0, 0.0);
      assertRejected(bridge, batch, "ray 1 needs a positive max_distance_m");
      batch.setRay(1, 0.0, 0.0, 1.5, 1.0, 0.0, 0.0, 10.0);
      batch.setFilter(1, 1, RaycastBatch.ALL_GEOM_GROUPS, true); // The scene has one body.
      assertRejected(bridge, batch, "ray 1 excludes a body that does not exist");
      assertEquals(3.95, batch.distanceMeters(1), TOLERANCE);

      assertThrows(IllegalArgumentException.class, () -> batch.setFilter(0, -2, 1, true));
      assertThrows(IllegalArgumentException.class, () -> batch.setFilter(0, -1, 0, true));
      assertThrows(IllegalArgumentException.class, () -> batch.setFilter(0, -1, 1 << 6, true));
      assertThrows(IllegalArgumentException.class, () -> bridge.createRaycastBatch(0));
      assertThrows(IndexOutOfBoundsException.class, () -> batch.distanceMeters(2));
    }
  }

  @Test
  void warmLoopAllocatesNothing() {
    Assumptions.assumeTrue(
        ManagementFactory.getThreadMXBean() instanceof com.sun.management.ThreadMXBean,
        "This JVM does not report allocated bytes per thread");
    var threads = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
    try (NativePhysicsBridge bridge = openBridge(BOXES_MJCF)) {
      RaycastBatch batch = bridge.createRaycastBatch(16);
      // Compilation happens at an unknown time, so keep the best window instead of a fixed warm-up.
      long best = Long.MAX_VALUE;
      double sum = 0.0;
      for (int window = 0; window < MAX_WINDOWS && best > 0L; window++) {
        long before = threads.getCurrentThreadAllocatedBytes();
        for (int cast = 0; cast < CASTS_PER_WINDOW; cast++) {
          for (int i = 0; i < batch.rayCount(); i++) {
            batch.setRay(i, 0.001 * cast, 0.0, 1.5, 1.0, 0.1 * i, 0.0, 10.0);
          }
          bridge.castRays(batch);
          for (int i = 0; i < batch.rayCount(); i++) {
            sum += batch.distanceMeters(i) + batch.normalX(i) + batch.hitBodyIndex(i);
          }
        }
        best = Math.min(best, threads.getCurrentThreadAllocatedBytes() - before);
      }
      assertTrue(Double.isFinite(sum));
      assertEquals(0L, best, "bytes in " + CASTS_PER_WINDOW + " casts");
    }
  }

  private static void assertRejected(
      final NativePhysicsBridge bridge, final RaycastBatch batch, final String reason) {
    IllegalArgumentException thrown =
        assertThrows(IllegalArgumentException.class, () -> bridge.castRays(batch));
    String message = String.valueOf(thrown.getMessage());
    assertTrue(message.endsWith(reason), message);
  }

  private static void assertHit(
      final NativePhysicsBridge bridge,
      final RaycastBatch batch,
      final int index,
      final String geom,
      final int body,
      final double distance) {
    assertTrue(batch.hasHit(index), "ray " + index + " missed");
    assertEquals(geom, bridge.geomName(batch.hitGeomId(index)));
    assertEquals(body, batch.hitBodyIndex(index));
    assertEquals(distance, batch.distanceMeters(index), TOLERANCE);
  }

  private static void assertMiss(final RaycastBatch batch, final int index) {
    assertFalse(batch.hasHit(index), "ray " + index + " hit geom " + batch.hitGeomId(index));
    assertEquals(-1.0, batch.distanceMeters(index));
    assertEquals(-1, batch.hitBodyIndex(index));
    assertEquals(0.0, batch.normalX(index));
  }

  private static void assertSameHit(
      final RaycastBatch expected,
      final int expectedIndex,
      final RaycastBatch actual,
      final int actualIndex) {
    assertEquals(expected.hitGeomId(expectedIndex), actual.hitGeomId(actualIndex));
    assertEquals(
        Double.doubleToRawLongBits(expected.distanceMeters(expectedIndex)),
        Double.doubleToRawLongBits(actual.distanceMeters(actualIndex)));
    assertEquals(
        Double.doubleToRawLongBits(expected.normalX(expectedIndex)),
        Double.doubleToRawLongBits(actual.normalX(actualIndex)));
  }

  /** Returns distance, normal XYZ and box index of the first box a ray enters, or null. */
  private static double @Nullable [] nearestBox(final double[] ray) {
    double length = Math.sqrt(ray[3] * ray[3] + ray[4] * ray[4] + ray[5] * ray[5]);
    double[] best = null;
    for (int b = 0; b < BOXES.length; b++) {
      double[] box = BOXES[b];
      double cos = Math.cos(Math.toRadians(box[6]));
      double sin = Math.sin(Math.toRadians(box[6]));
      double[] origin = intoBox(ray[0] - box[0], ray[1] - box[1], ray[2] - box[2], cos, sin);
      double[] step = intoBox(ray[3] / length, ray[4] / length, ray[5] / length, cos, sin);
      double enter = Double.NEGATIVE_INFINITY;
      double leave = Double.POSITIVE_INFINITY;
      int enterAxis = 0;
      int leaveAxis = 0;
      for (int axis = 0; axis < 3; axis++) {
        double toLow = (-box[3 + axis] - origin[axis]) / step[axis];
        double toHigh = (box[3 + axis] - origin[axis]) / step[axis];
        if (Math.min(toLow, toHigh) > enter) {
          enter = Math.min(toLow, toHigh);
          enterAxis = axis;
        }
        if (Math.max(toLow, toHigh) < leave) {
          leave = Math.max(toLow, toHigh);
          leaveAxis = axis;
        }
      }
      if (leave < Math.max(enter, 0.0)) {
        continue;
      }
      // A ray that starts inside a box hits the far side, whose normal points along the ray.
      boolean inside = enter < 0.0;
      double distance = inside ? leave : enter;
      if (best == null || distance < best[0]) {
        int axis = inside ? leaveAxis : enterAxis;
        double sign = Math.signum(step[axis]) * (inside ? 1.0 : -1.0);
        best =
            new double[] {
              distance,
              axis == 0 ? sign * cos : axis == 1 ? -sign * sin : 0.0,
              axis == 0 ? sign * sin : axis == 1 ? sign * cos : 0.0,
              axis == 2 ? sign : 0.0,
              b
            };
      }
    }
    return best;
  }

  /** Turns a vector from world axes into the axes of a box that is turned about Z. */
  private static double[] intoBox(
      final double x, final double y, final double z, final double cos, final double sin) {
    return new double[] {cos * x + sin * y, -sin * x + cos * y, z};
  }
}
