// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Locale;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.spi.SeasonFieldManifest;

/**
 * Contact response of the built-in chassis against the rigid field walls and against another
 * chassis.
 *
 * <p>The scenes have no drive model, so only contact, gravity and the air of the arena act on the
 * robots. Robot contacts are frictionless ({@code condim="1"}), also on the carpet.
 */
@SuppressWarnings("deprecation") // Uses the arena model behind YapsWorld.
final class BumperContactResponseTest {

  private static final double MASS_KILOGRAMS = 55.0;
  private static final double GRAVITY = 9.80665;
  private static final double COM_HEIGHT_METERS =
      RobotSimulationConfig.DEFAULT_CENTER_OF_MASS_HEIGHT_METERS;
  private static final int SETTLE_STEPS = 250;

  /** Upper bound of the rebound speed over the impact speed of the soft, damped robot contact. */
  private static final double MAX_RESTITUTION = 0.35;

  /** Deepest overlap accepted during an impact. The smallest robot half width is 0.35 m. */
  private static final double MAX_PENETRATION_METERS = 0.12;

  private static final double MAX_RESTING_PENETRATION_METERS = 0.005;

  /** The two robot shapes of {@link ArenaMjcf}. */
  private enum Shape {
    /** One box, used on a field without field parts. */
    BOX(0.35, 0.15, 0.0, "size=\"0.35 0.35 0.15\""),
    /** Bumper box on four wheel spheres, used with an {@link ArenaFieldConfig}. */
    BUMPER(0.42, 0.10, 0.03, "size=\"0.4200 0.4200 0.1000\"");

    private final double halfWidth;
    private final double halfHeight;
    private final double centerZ;
    private final String mjcfSize;

    Shape(
        final double halfWidth,
        final double halfHeight,
        final double centerZ,
        final String mjcfSize) {
      this.halfWidth = halfWidth;
      this.halfHeight = halfHeight;
      this.centerZ = centerZ;
      this.mjcfSize = mjcfSize;
    }
  }

  /** Body state in the order of {@link NativePhysicsBridge#copyBodyState}. */
  private record State(
      double x,
      double y,
      double z,
      double qw,
      double qx,
      double qy,
      double qz,
      double vx,
      double vy,
      double vz,
      double wx,
      double wy,
      double wz) {

    static State read(final NativePhysicsBridge bridge, final int body) {
      double[] s = new double[NativePhysicsBridge.BODY_STATE_VALUES];
      bridge.copyBodyState(body, s);
      return new State(
          s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], s[11], s[12]);
    }

    /** Returns the rotation matrix from body to world axes, row by row. */
    double[][] rotation() {
      return new double[][] {
        {1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)},
        {2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)},
        {2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)}
      };
    }

    double yaw() {
      double[][] r = rotation();
      return Math.atan2(r[1][0], r[0][0]);
    }

    /** Returns the position of the center of mass. */
    double[] comPosition() {
      double[][] r = rotation();
      double h = COM_HEIGHT_METERS - ArenaMjcf.RESTING_HEIGHT_METERS;
      return new double[] {x + h * r[0][2], y + h * r[1][2], z + h * r[2][2]};
    }

    /** Returns the velocity of the center of mass. */
    double[] comVelocity() {
      double[] com = comPosition();
      double rx = com[0] - x;
      double ry = com[1] - y;
      double rz = com[2] - z;
      return new double[] {vx + wy * rz - wz * ry, vy + wz * rx - wx * rz, vz + wx * ry - wy * rx};
    }

    /** Returns the angular momentum about the center of mass in world axes. */
    double[] spinMomentum(final double[] inertia) {
      double[][] r = rotation();
      double[] diagonal = {inertia[0], inertia[0], inertia[1]};
      double[] world = new double[3];
      for (int axis = 0; axis < 3; axis++) {
        double bodyRate = r[0][axis] * wx + r[1][axis] * wy + r[2][axis] * wz;
        for (int row = 0; row < 3; row++) {
          world[row] += r[row][axis] * diagonal[axis] * bodyRate;
        }
      }
      return world;
    }

    double speed() {
      double[] v = comVelocity();
      return Math.hypot(v[0], v[1]);
    }

    /** Returns the kinetic plus potential energy. */
    double energy(final double[] inertia) {
      double[] v = comVelocity();
      double[] spin = spinMomentum(inertia);
      double linear = 0.5 * MASS_KILOGRAMS * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      double rotational = 0.5 * (spin[0] * wx + spin[1] * wy + spin[2] * wz);
      return linear + rotational + MASS_KILOGRAMS * GRAVITY * comPosition()[2];
    }

    /** Returns how far the deepest box corner is beyond a wall, negative when clear of all. */
    double wallPenetration(final Shape shape, final SeasonFieldManifest field) {
      double[][] r = rotation();
      double deepest = Double.NEGATIVE_INFINITY;
      for (int corner = 0; corner < 8; corner++) {
        double bx = (corner & 1) == 0 ? -shape.halfWidth : shape.halfWidth;
        double by = (corner & 2) == 0 ? -shape.halfWidth : shape.halfWidth;
        double bz = shape.centerZ + ((corner & 4) == 0 ? -shape.halfHeight : shape.halfHeight);
        double px = x + r[0][0] * bx + r[0][1] * by + r[0][2] * bz;
        double py = y + r[1][0] * bx + r[1][1] * by + r[1][2] * bz;
        double beyondX = Math.max(-px, px - field.fieldLengthMeters());
        double beyondY = Math.max(-py, py - field.fieldWidthMeters());
        deepest = Math.max(deepest, Math.max(beyondX, beyondY));
      }
      return deepest;
    }
  }

  @ParameterizedTest
  @CsvSource({
    "BOX, 15", "BOX, 30", "BOX, 45", "BOX, 60",
    "BUMPER, 15", "BUMPER, 30", "BUMPER, 45", "BUMPER, 60"
  })
  void obliqueWallImpactKeepsTangentialSpeedAndDampsNormalSpeed(
      final Shape shape, final double angleDegrees) {
    SeasonFieldManifest field = ArenaTestScenes.manifest();
    double speed = 4.0;
    double tangential = speed * Math.cos(Math.toRadians(angleDegrees));
    double normal = speed * Math.sin(Math.toRadians(angleDegrees));
    try (NativePhysicsBridge bridge = open(shape, 1)) {
      place(bridge, 0, 5.0, shape.halfWidth + 0.2, 0.0);
      settle(bridge);
      bridge.setBodyVelocity(0, tangential, -normal, 0.0, 0.0, 0.0, 0.0);

      double deepest = Double.NEGATIVE_INFINITY;
      for (int step = 0; step < 300; step++) {
        bridge.step(ArenaTestScenes.STEP_SECONDS);
        deepest = Math.max(deepest, State.read(bridge, 0).wallPenetration(shape, field));
      }

      State end = State.read(bridge, 0);
      double[] velocity = end.comVelocity();
      assertTrue(deepest > 0.0, "The robot never reached the wall");
      assertTrue(deepest < MAX_PENETRATION_METERS, "Penetration " + deepest);
      double retention = velocity[0] / tangential;
      assertTrue(retention >= 0.98 && retention <= 1.005, "Tangential retention " + retention);
      double restitution = velocity[1] / normal;
      assertTrue(
          restitution >= -0.01 && restitution <= MAX_RESTITUTION, "Restitution " + restitution);
      assertEquals(0.0, end.wz(), 0.2, "A flat, frictionless hit must not spin the robot");
    }
  }

  @ParameterizedTest
  @CsvSource({
    "BOX, 0, 5", "BOX, 0, 8", "BOX, 45, 5", "BOX, 45, 8",
    "BUMPER, 0, 5", "BUMPER, 0, 8", "BUMPER, 45, 5", "BUMPER, 45, 8"
  })
  void highSpeedCornerImpactStaysInsideTheFieldAndResolves(
      final Shape shape, final double yawDegrees, final double speedPerAxis) {
    SeasonFieldManifest field = ArenaTestScenes.manifest();
    double[] inertia = ArenaMjcf.robotInertia(MASS_KILOGRAMS, shape == Shape.BUMPER);
    try (NativePhysicsBridge bridge = open(shape, 1)) {
      place(bridge, 0, 1.0, 1.0, Math.toRadians(yawDegrees));
      settle(bridge);
      bridge.setBodyVelocity(0, -speedPerAxis, -speedPerAxis, 0.0, 0.0, 0.0, 0.0);
      State start = State.read(bridge, 0);
      double initialEnergy = start.energy(inertia);

      double deepest = Double.NEGATIVE_INFINITY;
      for (int step = 0; step < 500; step++) {
        bridge.step(ArenaTestScenes.STEP_SECONDS);
        State now = State.read(bridge, 0);
        deepest = Math.max(deepest, now.wallPenetration(shape, field));
        assertTrue(now.z() < 0.35, "The robot was launched to z=" + now.z());
        assertTrue(now.rotation()[2][2] > 0.9, "The robot tipped over at step " + step);
        assertEnergyNotAbove(initialEnergy, now.energy(inertia));
      }

      State end = State.read(bridge, 0);
      assertTrue(deepest > 0.0, "The robot never reached the corner");
      assertTrue(deepest < MAX_PENETRATION_METERS, "Penetration " + deepest);
      assertTrue(
          end.wallPenetration(shape, field) < MAX_RESTING_PENETRATION_METERS,
          "The robot is still inside a wall");
      assertTrue(end.speed() <= MAX_RESTITUTION * start.speed(), "Rebound speed " + end.speed());
      assertNoDroppedContacts(bridge);
    }
  }

  @ParameterizedTest
  @CsvSource({
    // shape, lateral offset in m, speed of A toward +X, speed of B toward -X
    "BOX, 0.0, 3.0, 3.0",
    "BOX, 0.4, 3.0, 3.0",
    "BOX, 0.4, 3.5, 1.0",
    "BUMPER, 0.0, 3.0, 3.0",
    "BUMPER, 0.4, 3.0, 3.0",
    "BUMPER, 0.4, 3.5, 1.0"
  })
  void twoChassisCollisionConservesMomentumAndDoesNotAddEnergy(
      final Shape shape, final double offset, final double speedA, final double speedB) {
    double[] inertia = ArenaMjcf.robotInertia(MASS_KILOGRAMS, shape == Shape.BUMPER);
    try (NativePhysicsBridge bridge = open(shape, 2)) {
      place(bridge, 0, 7.2, 4.0 - 0.5 * offset, 0.0);
      place(bridge, 1, 8.8, 4.0 + 0.5 * offset, 0.0);
      settle(bridge);
      bridge.setBodyVelocity(0, speedA, 0.0, 0.0, 0.0, 0.0, 0.0);
      bridge.setBodyVelocity(1, -speedB, 0.0, 0.0, 0.0, 0.0, 0.0);

      State a = State.read(bridge, 0);
      State b = State.read(bridge, 1);
      final double[] initialMomentum = linearMomentum(a, b);
      final double initialAngular = angularMomentumZ(a, b, inertia);
      final double initialEnergy = a.energy(inertia) + b.energy(inertia);
      // 2 percent of one robot's momentum, and of that momentum at a 0.35 m lever. The air of the
      // arena takes less than this.
      double momentumTolerance = 0.02 * MASS_KILOGRAMS * speedA;
      double angularTolerance = 0.35 * momentumTolerance;

      double deepest = Double.NEGATIVE_INFINITY;
      for (int step = 0; step < 300; step++) {
        bridge.step(ArenaTestScenes.STEP_SECONDS);
        a = State.read(bridge, 0);
        b = State.read(bridge, 1);
        deepest = Math.max(deepest, overlap(shape, a, b));
        double[] momentum = linearMomentum(a, b);
        assertEquals(initialMomentum[0], momentum[0], momentumTolerance, "Momentum X");
        assertEquals(initialMomentum[1], momentum[1], momentumTolerance, "Momentum Y");
        assertEquals(
            initialAngular,
            angularMomentumZ(a, b, inertia),
            angularTolerance,
            "Angular momentum about Z");
        assertEnergyNotAbove(initialEnergy, a.energy(inertia) + b.energy(inertia));
      }

      assertTrue(deepest > 0.0, "The robots never touched");
      assertTrue(deepest < MAX_PENETRATION_METERS, "Penetration " + deepest);
      assertTrue(overlap(shape, a, b) < MAX_RESTING_PENETRATION_METERS, "Still overlapping");
      assertTrue(a.x() < b.x(), "The robots passed through each other");
      if (offset == 0.0) {
        double restitution = (b.comVelocity()[0] - a.comVelocity()[0]) / (speedA + speedB);
        assertTrue(
            restitution >= -0.01 && restitution <= MAX_RESTITUTION, "Restitution " + restitution);
        assertEquals(0.0, a.wz(), 0.1);
        assertEquals(0.0, b.wz(), 0.1);
      } else {
        assertTrue(Math.abs(a.wz()) > 0.3, "An offset hit must spin robot A");
        assertTrue(Math.abs(b.wz()) > 0.3, "An offset hit must spin robot B");
      }
      assertNoDroppedContacts(bridge);
    }
  }

  /** Opens the arena of {@link ArenaMjcf} with four rigid walls and no game pieces. */
  private static NativePhysicsBridge open(final Shape shape, final int robotCount) {
    SeasonFieldManifest manifest = ArenaTestScenes.manifest();
    @Nullable ArenaFieldConfig parts =
        shape == Shape.BOX
            ? null
            : new ArenaFieldConfig(
                manifest.fieldLengthMeters(),
                manifest.fieldWidthMeters(),
                null,
                List.of(),
                List.of(),
                List.of());
    String mjcf =
        new ArenaMjcf(
                manifest,
                ArenaTestScenes.STEP_SECONDS,
                MASS_KILOGRAMS,
                COM_HEIGHT_METERS,
                robotCount,
                null,
                0,
                ArenaTestScenes.RADIUS,
                ArenaTestScenes.MASS,
                List.of(),
                parts,
                "",
                true,
                GamePieceVariationSpec.none(),
                0L)
            .build();
    // Fails if the robot shape changes, so the penetration measurements cannot go stale.
    assertTrue(
        mjcf.contains(shape.mjcfSize),
        () -> String.format(Locale.ROOT, "%s geometry changed: %s", shape, mjcf));
    return ArenaTestScenes.open(mjcf);
  }

  private static void place(
      final NativePhysicsBridge bridge,
      final int body,
      final double x,
      final double y,
      final double yawRadians) {
    bridge.setBodyPose(
        body,
        x,
        y,
        ArenaMjcf.RESTING_HEIGHT_METERS,
        Math.cos(0.5 * yawRadians),
        0.0,
        0.0,
        Math.sin(0.5 * yawRadians),
        true);
  }

  private static void settle(final NativePhysicsBridge bridge) {
    for (int step = 0; step < SETTLE_STEPS; step++) {
      bridge.step(ArenaTestScenes.STEP_SECONDS);
    }
  }

  private static double[] linearMomentum(final State first, final State second) {
    double[] va = first.comVelocity();
    double[] vb = second.comVelocity();
    return new double[] {MASS_KILOGRAMS * (va[0] + vb[0]), MASS_KILOGRAMS * (va[1] + vb[1])};
  }

  /** Returns the orbital plus spin angular momentum about the vertical axis at (8, 4). */
  private static double angularMomentumZ(
      final State first, final State second, final double[] inertia) {
    double total = 0.0;
    for (State robot : List.of(first, second)) {
      double[] p = robot.comPosition();
      double[] v = robot.comVelocity();
      total += MASS_KILOGRAMS * ((p[0] - 8.0) * v[1] - (p[1] - 4.0) * v[0]);
      total += robot.spinMomentum(inertia)[2];
    }
    return total;
  }

  /** Returns the overlap depth of two yawed square footprints, by separating axes. */
  private static double overlap(final Shape shape, final State first, final State second) {
    double depth = Double.POSITIVE_INFINITY;
    for (double base : new double[] {first.yaw(), second.yaw()}) {
      for (double axis : new double[] {base, base + 0.5 * Math.PI}) {
        double distance =
            Math.abs(
                (second.x() - first.x()) * Math.cos(axis)
                    + (second.y() - first.y()) * Math.sin(axis));
        double reach = reach(shape, first.yaw() - axis) + reach(shape, second.yaw() - axis);
        depth = Math.min(depth, reach - distance);
      }
    }
    return depth;
  }

  private static double reach(final Shape shape, final double angle) {
    return shape.halfWidth * (Math.abs(Math.cos(angle)) + Math.abs(Math.sin(angle)));
  }

  private static void assertEnergyNotAbove(final double initial, final double current) {
    // The slack covers the energy stored in the settled carpet contact.
    assertTrue(
        current <= initial * 1.001 + 1.0,
        "Energy grew from " + initial + " J to " + current + " J");
  }

  private static void assertNoDroppedContacts(final NativePhysicsBridge bridge) {
    assertEquals(0, bridge.contactBufferFullWarnings());
    assertEquals(0, bridge.constraintBufferFullWarnings());
  }
}
