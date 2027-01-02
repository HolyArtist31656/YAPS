// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;

/** Checks the rotations from {@link SimGamePieces#getOrientedPoses}. */
final class GamePieceOrientedPosesTest {

  private static final double RADIUS = ArenaTestScenes.RADIUS;
  private static final Quaternion IDENTITY = new Quaternion(1.0, 0.0, 0.0, 0.0);

  private static SimWorldConfig config() {
    return new SimWorldConfig(new RobotSimConfig())
        .withGamePieceCount(4)
        .withFieldOrigin(FieldOrigin.BLUE)
        .withAerodynamics(AerodynamicsMode.SATURATING_NATHAN);
  }

  private static SimWorld open() {
    return new SimWorld(
        config().withNativeRequired(true), NativeLibraryTestSupport.requireMujoco());
  }

  private static Quaternion rotation(final SimWorld world, final int activeIndex) {
    return world
        .getGamePieces()
        .getOrientedPoses(FieldOrigin.BLUE)
        .get(activeIndex)
        .getRotation()
        .getQuaternion();
  }

  private static double norm(final Quaternion rotation) {
    return Math.sqrt(
        rotation.getW() * rotation.getW()
            + rotation.getX() * rotation.getX()
            + rotation.getY() * rotation.getY()
            + rotation.getZ() * rotation.getZ());
  }

  /** Compares two rotations. A quaternion and its negative are the same one. */
  private static void assertSameRotation(final Quaternion expected, final Quaternion actual) {
    double dot =
        expected.getW() * actual.getW()
            + expected.getX() * actual.getX()
            + expected.getY() * actual.getY()
            + expected.getZ() * actual.getZ();
    assertEquals(1.0, Math.abs(dot), 1e-9, expected + " and " + actual);
  }

  @Test
  void everyQuaternionHasLengthOneInFlightAndOnTheCarpet() {
    try (SimWorld world = open()) {
      SimGamePieces pieces = world.getGamePieces();
      pieces.launch(
          0,
          new Translation3d(2.0, 1.0, 1.0),
          new Translation3d(6.0, 0.0, 6.0),
          new Translation3d(40.0, -350.0, 90.0));
      pieces.launch(
          2,
          new Translation3d(4.0, 6.5, 0.2),
          new Translation3d(3.0, 0.5, 0.0),
          Translation3d.ZERO);
      for (int tick = 0; tick < 150; tick++) {
        world.simIterate();
        for (FieldOrigin origin : FieldOrigin.values()) {
          List<Pose3d> poses = pieces.getOrientedPoses(origin);
          assertEquals(2, poses.size());
          for (Pose3d pose : poses) {
            assertEquals(1.0, norm(pose.getRotation().getQuaternion()), 1e-12);
          }
        }
      }
      assertTrue(Math.abs(rotation(world, 0).getW()) < 0.9999, "piece 0 did not turn");
      assertTrue(Math.abs(rotation(world, 1).getW()) < 0.9999, "piece 2 did not roll");
    }
  }

  @Test
  void rotationFollowsTheSpinAroundTheWorldAxes() {
    double spin = 5.0;
    for (int axis = 0; axis < 3; axis++) {
      try (SimWorld world = open()) {
        double[] w = new double[3];
        w[axis] = spin;
        world
            .getGamePieces()
            .launch(
                0,
                new Translation3d(4.0, 2.0, 2.0),
                new Translation3d(0.0, 0.0, 3.0),
                new Translation3d(w[0], w[1], w[2]));
        for (int tick = 0; tick < 10; tick++) {
          world.simIterate();
        }
        Quaternion q = rotation(world, 0);
        double[] vector = {q.getX(), q.getY(), q.getZ()};
        double angle = 2.0 * Math.atan2(vector[axis], q.getW());
        // The air slows a spin this small by far less than 1 percent in 0.2 s.
        assertEquals(spin * 0.2, angle, 0.01, "axis " + axis);
        assertEquals(0.0, vector[(axis + 1) % 3], 1e-9);
        assertEquals(0.0, vector[(axis + 2) % 3], 1e-9);
      }
    }
  }

  @Test
  void aRollingPieceTurnsByItsPathOverItsRadius() {
    try (SimWorld world = open()) {
      SimGamePieces pieces = world.getGamePieces();
      pieces.launch(
          0,
          new Translation3d(4.0, 1.5, RADIUS),
          new Translation3d(1.0, 0.0, 0.0),
          new Translation3d(0.0, 1.0 / RADIUS, 0.0));
      for (int tick = 0; tick < 10; tick++) {
        world.simIterate();
      }
      Pose3d pose = pieces.getOrientedPoses(FieldOrigin.BLUE).get(0);
      Quaternion q = pose.getRotation().getQuaternion();
      double angle = 2.0 * Math.atan2(q.getY(), q.getW());
      double path = pose.getX() - 4.0;
      assertTrue(path > 0.1, "path " + path);
      assertEquals(path / RADIUS, angle, 0.05 * path / RADIUS);
    }
  }

  @Test
  void onlyTheRotationDiffersFromGetPoses() {
    try (SimWorld world = open()) {
      SimGamePieces pieces = world.getGamePieces();
      pieces.launch(
          1,
          new Translation3d(4.0, 2.0, 2.0),
          new Translation3d(2.0, 1.0, 3.0),
          new Translation3d(20.0, -30.0, 10.0));
      pieces.place(3, new Translation3d(6.0, 2.0, RADIUS));
      for (int tick = 0; tick < 7; tick++) {
        world.simIterate();
      }
      for (FieldOrigin origin : FieldOrigin.values()) {
        List<Pose3d> plain = pieces.getPoses(origin);
        List<Pose3d> oriented = pieces.getOrientedPoses(origin);
        assertEquals(plain.size(), oriented.size());
        Quaternion frame = plain.get(0).getRotation().getQuaternion();
        assertSameRotation(
            origin == FieldOrigin.CENTER_RED ? new Quaternion(0.0, 0.0, 0.0, 1.0) : IDENTITY,
            frame);
        for (int i = 0; i < plain.size(); i++) {
          assertEquals(plain.get(i).getTranslation(), oriented.get(i).getTranslation());
        }
        // The same spin seen from the other side: the frame turns first, then the piece.
        assertSameRotation(
            frame.times(rotation(world, 0)), oriented.get(0).getRotation().getQuaternion());
      }
    }
  }

  @Test
  void placingAndLaunchingStartWithoutRotation() {
    try (SimWorld world = open()) {
      SimGamePieces pieces = world.getGamePieces();
      Translation3d start = new Translation3d(4.0, 2.0, 2.0);
      Translation3d spin = new Translation3d(0.0, -50.0, 0.0);
      pieces.launch(0, start, Translation3d.ZERO, spin);
      world.simIterate();
      assertTrue(Math.abs(rotation(world, 0).getW()) < 0.99);
      pieces.launch(0, start, Translation3d.ZERO, spin);
      assertSameRotation(IDENTITY, rotation(world, 0));
      world.simIterate();
      pieces.park(0);
      assertEquals(List.of(), pieces.getOrientedPoses(FieldOrigin.BLUE));
      pieces.place(0, start);
      assertSameRotation(IDENTITY, rotation(world, 0));
    }
  }

  @Test
  void aHeadlessWorldReturnsPiecesWithoutRotation() {
    try (SimWorld world = new SimWorld(config().withHeadless(true))) {
      world.getGamePieces().place(2, new Translation3d(4.0, 2.0, 1.0));
      world.simIterate();
      assertEquals(1, world.getGamePieces().getOrientedPoses(FieldOrigin.BLUE).size());
      assertSameRotation(IDENTITY, rotation(world, 0));
    }
  }
}
