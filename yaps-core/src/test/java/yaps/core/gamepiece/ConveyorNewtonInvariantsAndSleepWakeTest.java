// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.scene.MjcfSceneBuilder;
import yaps.core.scene.SurfaceMaterial;

/**
 * Gate V-06: the four conveyor invariants of Newton issue 3489, spindexer transport, bumper ride-up
 * and waking of sleeping bodies, all in live MuJoCo.
 *
 * <p>YAPS has no conveyor class. The belts here are static boxes with the MJCF attribute {@code
 * surfacevel}, and the scenes have no air. Every test is skipped without a MuJoCo build of the
 * native library.
 */
final class ConveyorNewtonInvariantsAndSleepWakeTest {

  private static final double GRAVITY = 9.80665;
  private static final double KILOHERTZ = 0.001;
  private static final double BALL_RADIUS = ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters();
  private static final double BALL_MASS = ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms();

  private static final double BELT_SPEED = 3.0;
  private static final double BELT_MU = 0.3;
  private static final double BELT_HALF_THICKNESS = 0.05;

  private static final double PARCEL_MASS = 1.0;
  private static final double PARCEL_HALF_LENGTH = 0.10;

  // A multiple of no strip width below. If a side of the parcel is flush with a seam, the next
  // strip touches that side too and drags it with far more than mu * m * g.
  private static final double PARCEL_HALF_WIDTH = 0.09;
  private static final double PARCEL_HALF_HEIGHT = 0.02;

  private static final double TETHER_STIFFNESS = 200.0;
  private static final double TETHER_DAMPING = 20.0;

  // Indices into the state of NativePhysicsBridge.copyBodyState.
  private static final int X = 0;
  private static final int Y = 1;
  private static final int Z = 2;
  private static final int QX = 4;
  private static final int QY = 5;
  private static final int VX = 7;
  private static final int VY = 8;
  private static final int VZ = 9;
  private static final int WX = 10;
  private static final int WZ = 12;

  // ---- Scenes ----

  private static String document(final String option, final String world, final String rest) {
    return String.format(
        Locale.ROOT,
        """
        <mujoco model="gate_v06">
          <compiler angle="radian"/>
          <option cone="elliptic">%s</option>
          <default><geom condim="3" friction="%.3f 0.005 0.0001" solref="0.02 1"/></default>
          <worldbody>%s</worldbody>
          %s
        </mujoco>
        """,
        option,
        BELT_MU,
        world,
        rest);
  }

  private static String document(final String world) {
    return document("", world, "");
  }

  /** Returns a belt with its top at Z = 0 that moves toward +X. */
  private static String belt(
      final double fromX,
      final double toX,
      final double fromY,
      final double toY,
      final double speed) {
    return String.format(
        Locale.ROOT,
        "<geom type=\"box\" pos=\"%.6f %.6f %.6f\" size=\"%.6f %.6f %.6f\""
            + " surfacevel=\"%.6f 0 0 0 0 0\"/>",
        0.5 * (fromX + toX),
        0.5 * (fromY + toY),
        -BELT_HALF_THICKNESS,
        0.5 * (toX - fromX),
        0.5 * (toY - fromY),
        BELT_HALF_THICKNESS,
        speed);
  }

  /** Returns a belt like {@link #belt} at {@link #BELT_SPEED} whose ends are round. */
  private static String beltWithPulleys(final double fromX, final double toX) {
    double radius = BELT_HALF_THICKNESS;
    StringBuilder geoms =
        new StringBuilder(belt(fromX + radius, toX - radius, -0.3, 0.3, BELT_SPEED));
    for (double x : new double[] {fromX + radius, toX - radius}) {
      // The axis of the cylinder points toward -Y, so a negative spin moves the top toward +X.
      geoms.append(
          String.format(
              Locale.ROOT,
              "<geom type=\"cylinder\" size=\"%.6f 0.3\" pos=\"%.6f 0 %.6f\""
                  + " euler=\"%.17g 0 0\" surfacevel=\"0 0 0 0 0 %.6f\"/>",
              radius,
              x,
              -radius,
              0.5 * Math.PI,
              -BELT_SPEED / radius));
    }
    return geoms.toString();
  }

  private static String ball(final double x, final double y, final double z, final String contact) {
    return String.format(
        Locale.ROOT,
        "<body pos=\"%.6f %.6f %.6f\"><freejoint/>"
            + "<geom type=\"sphere\" size=\"%.6f\" mass=\"%.6f\" %s/></body>",
        x,
        y,
        z,
        BALL_RADIUS,
        BALL_MASS,
        contact);
  }

  private static String parcelGeom() {
    return String.format(
        Locale.ROOT,
        "<geom type=\"box\" size=\"%.6f %.6f %.6f\" mass=\"%.6f\"/>",
        PARCEL_HALF_LENGTH,
        PARCEL_HALF_WIDTH,
        PARCEL_HALF_HEIGHT,
        PARCEL_MASS);
  }

  private static NativePhysicsBridge open(
      final String mjcf, final double gravity, final double stepSeconds, final int threads) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            new PhysicsKernelConfig()
                .withGravityMetersPerSecondSquared(gravity)
                .withSubstepSeconds(stepSeconds)
                .withWorkerThreads(threads));
    try {
      bridge.loadMjcf(mjcf);
      return bridge;
    } catch (RuntimeException | Error ex) {
      bridge.close();
      throw ex;
    }
  }

  private static NativePhysicsBridge open(final String mjcf) {
    return open(mjcf, -GRAVITY, KILOHERTZ, 1);
  }

  private static double[] state(final NativePhysicsBridge bridge, final int body) {
    double[] state = new double[NativePhysicsBridge.BODY_STATE_VALUES];
    bridge.copyBodyState(body, state);
    return state;
  }

  private static void run(final NativePhysicsBridge bridge, final int steps) {
    for (int step = 0; step < steps; step++) {
      bridge.step(KILOHERTZ);
    }
  }

  private static void assertNoDroppedContacts(final NativePhysicsBridge bridge) {
    assertEquals(0, bridge.contactBufferFullWarnings());
    assertEquals(0, bridge.constraintBufferFullWarnings());
  }

  // ---- Invariant 1: handoff between belts ----

  /** The gap of 2 mm is what two real belts leave between them. */
  @ParameterizedTest
  @ValueSource(doubles = {0.0, 0.002})
  void handoffKeepsTheSpeedOfARollingBall(final double gap) {
    // A solid sphere that starts at rest on a belt ends up rolling at 2/7 of the belt speed.
    double rolling = 2.0 / 7.0 * BELT_SPEED;
    String load = ball(0.0, 0.0, BALL_RADIUS, "");
    String single = belt(-0.5, 3.0, -0.3, 0.3, BELT_SPEED);
    String three =
        belt(-0.5, 0.4, -0.3, 0.3, BELT_SPEED)
            + belt(0.4 + gap, 0.9, -0.3, 0.3, BELT_SPEED)
            + belt(0.9 + gap, 3.0, -0.3, 0.3, BELT_SPEED);
    try (NativePhysicsBridge reference = open(document(single + load));
        NativePhysicsBridge handoff = open(document(three + load))) {
      for (int step = 0; step < 1600; step++) {
        reference.step(KILOHERTZ);
        handoff.step(KILOHERTZ);
        double expected = state(reference, 0)[VX];
        // The ball rests 0.1 mm deep in the belt, so each seam slows it by about 1 percent.
        assertEquals(expected, state(handoff, 0)[VX], 0.02 * rolling, "speed at step " + step);
      }
      double[] end = state(handoff, 0);
      assertTrue(end[X] > 1.0, "The ball must cross both seams, x = " + end[X]);
      assertEquals(rolling, end[VX], 0.02 * rolling);
      assertEquals(0.0, end[VY], 1e-9);
    }
  }

  /**
   * These belts end in round pulleys, like real ones. Two plain boxes are not enough for a flat
   * parcel: its front edge, 0.1 mm deep in the first box, hits the end face of the second one and
   * loses a tenth of its speed.
   */
  @ParameterizedTest
  @ValueSource(doubles = {0.0, 0.005})
  void handoffKeepsTheSpeedOfAParcelThatMovesWithTheBelt(final double gap) {
    String belts =
        beltWithPulleys(-0.5, 0.4)
            + beltWithPulleys(0.4 + gap, 1.2)
            + beltWithPulleys(1.2 + gap, 4);
    String parcel =
        "<body pos=\"0 0 " + PARCEL_HALF_HEIGHT + "\"><freejoint/>" + parcelGeom() + "</body>";
    try (NativePhysicsBridge bridge = open(document(belts + parcel))) {
      bridge.setBodyVelocity(0, BELT_SPEED, 0.0, 0.0, 0.0, 0.0, 0.0);
      for (int step = 0; step < 800; step++) {
        bridge.step(KILOHERTZ);
        double[] now = state(bridge, 0);
        assertEquals(BELT_SPEED, now[VX], 0.005 * BELT_SPEED, "speed at step " + step);
        assertEquals(PARCEL_HALF_HEIGHT, now[Z], 0.001, "height at step " + step);
      }
      assertTrue(state(bridge, 0)[X] > 2.0, "The parcel must cross both seams");
    }
  }

  /** Holds a parcel over the seam at several places, where each belt carries another share. */
  @ParameterizedTest
  @ValueSource(doubles = {-0.15, -0.08, -0.03, 0.0, 0.03, 0.08, 0.15})
  void forceOnAParcelAcrossASeamIsNeitherDoubledNorLost(final double seamFromParcel) {
    double x =
        tetheredTraction(belt(-1.0, 1.0, -0.2, 0.2, 0.5), parcelGeom()).force / TETHER_STIFFNESS;
    double seam = x + seamFromParcel;
    String belts = belt(-1.0, seam, -0.2, 0.2, 0.5) + belt(seam, 1.0, -0.2, 0.2, 0.5);
    double expected = BELT_MU * PARCEL_MASS * GRAVITY;
    assertEquals(expected, tetheredTraction(belts, parcelGeom()).force, 0.02 * expected);
  }

  // ---- Invariant 2: number of contacts ----

  private record Traction(double force, double meanContacts) {}

  /**
   * Returns the mean pull on a spring that holds a parcel in place while the belt slips below it.
   */
  private static Traction tetheredTraction(final String belts, final String parcelGeoms) {
    String parcel =
        String.format(
            Locale.ROOT,
            "<body pos=\"0 0 %.6f\"><joint type=\"slide\" axis=\"1 0 0\" stiffness=\"%.3f\""
                + " damping=\"%.3f\"/><joint type=\"slide\" axis=\"0 0 1\"/>"
                + "<joint type=\"hinge\" axis=\"0 1 0\"/>%s</body>",
            PARCEL_HALF_HEIGHT,
            TETHER_STIFFNESS,
            TETHER_DAMPING,
            parcelGeoms);
    try (NativePhysicsBridge bridge = open(document(belts + parcel))) {
      run(bridge, 1000);
      int samples = 1500;
      double force = 0.0;
      double contacts = 0.0;
      for (int step = 0; step < samples; step++) {
        bridge.step(KILOHERTZ);
        force +=
            TETHER_STIFFNESS * bridge.jointPosition(0) + TETHER_DAMPING * bridge.jointVelocity(0);
        contacts += bridge.activeContactCount();
      }
      assertNoDroppedContacts(bridge);
      return new Traction(force / samples, contacts / samples);
    }
  }

  private static void assertSameForceWithMoreContacts(
      final Traction reference, final Traction divided, final double contactRatio) {
    double coulomb = BELT_MU * PARCEL_MASS * GRAVITY;
    assertEquals(coulomb, reference.force, 0.02 * coulomb, "one geom against mu * m * g");
    assertEquals(reference.force, divided.force, 0.02 * reference.force, "subdivided geoms");
    assertTrue(
        divided.meanContacts > contactRatio * reference.meanContacts,
        divided.meanContacts + " contacts against " + reference.meanContacts);
  }

  @ParameterizedTest
  @CsvSource({"2, 1.5", "8, 3.0", "16, 6.0"})
  void tractionDoesNotDependOnTheNumberOfBeltStrips(final int strips, final double contactRatio) {
    double beltSpeed = 0.5;
    double width = 0.4 / strips;
    StringBuilder belts = new StringBuilder();
    for (int i = 0; i < strips; i++) {
      belts.append(belt(-1.0, 1.0, -0.2 + i * width, -0.2 + (i + 1) * width, beltSpeed));
    }
    assertSameForceWithMoreContacts(
        tetheredTraction(belt(-1.0, 1.0, -0.2, 0.2, beltSpeed), parcelGeom()),
        tetheredTraction(belts.toString(), parcelGeom()),
        contactRatio);
  }

  @ParameterizedTest
  @CsvSource({"4, 1.5", "8, 5.0", "16, 15.0"})
  void tractionDoesNotDependOnTheNumberOfParcelFeet(final int perSide, final double contactRatio) {
    String belt = belt(-1.0, 1.0, -0.2, 0.2, 0.5);
    double radius = 0.01;
    StringBuilder feet = new StringBuilder();
    for (int i = 0; i < perSide; i++) {
      for (int j = 0; j < perSide; j++) {
        feet.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"sphere\" size=\"%.6f\" pos=\"%.6f %.6f %.6f\" mass=\"%.9f\"/>",
                radius,
                0.09 * (2.0 * i / (perSide - 1) - 1.0),
                0.09 * (2.0 * j / (perSide - 1) - 1.0),
                radius - PARCEL_HALF_HEIGHT,
                PARCEL_MASS / (perSide * perSide)));
      }
    }
    assertSameForceWithMoreContacts(
        tetheredTraction(belt, parcelGeom()),
        tetheredTraction(belt, feet.toString()),
        contactRatio);
  }

  // ---- Invariant 3: separation ----

  /** Shoots a ball out between two belts that squeeze it by 4 mm. */
  @ParameterizedTest
  @ValueSource(doubles = {2.0, 8.0, 15.0})
  void ballGetsNoImpulseOnceItNoLongerOverlapsABelt(final double beltSpeed) {
    double hoodZ = 2.0 * BALL_RADIUS - 0.004;
    String hood =
        String.format(
            Locale.ROOT,
            "<geom type=\"box\" pos=\"-0.5 0 %.6f\" size=\"0.5 0.3 0.05\""
                + " surfacevel=\"%.6f 0 0 0 0 0\"/>",
            hoodZ + 0.05,
            beltSpeed);
    String scene = belt(-1.0, 0.0, -0.3, 0.3, beltSpeed) + hood + ball(-0.9, 0.0, 0.5 * hoodZ, "");
    try (NativePhysicsBridge bridge = open(document(scene))) {
      int freeSteps = 0;
      int squeezedSteps = 0;
      double[] before = state(bridge, 0);
      while (before[X] < 0.3) {
        // Both belts end at X = 0, so past that the nearest point of each is its edge.
        double beyond = Math.max(before[X], 0.0);
        double overlap =
            BALL_RADIUS
                - Math.min(Math.hypot(beyond, before[Z]), Math.hypot(beyond, hoodZ - before[Z]));
        bridge.step(KILOHERTZ);
        double[] after = state(bridge, 0);
        if (overlap <= 0.0) {
          freeSteps++;
          assertEquals(0, bridge.activeContactCount(), "contacts at overlap " + overlap);
          assertEquals(before[VX], after[VX], 1e-12);
          assertEquals(before[VY], after[VY], 1e-12);
          assertEquals(before[VZ] - GRAVITY * KILOHERTZ, after[VZ], 1e-12);
          for (int axis = WX; axis <= WZ; axis++) {
            assertEquals(before[axis], after[axis], 1e-10);
          }
        } else {
          squeezedSteps++;
          assertEquals(0, freeSteps, "The ball touched a belt again");
        }
        before = after;
        assertTrue(squeezedSteps + freeSteps < 3000, "The ball is stuck at x = " + before[X]);
      }
      assertTrue(squeezedSteps > 20, "The belts must grip the ball first");
      assertTrue(freeSteps > 10, "free steps " + freeSteps);
      assertEquals(beltSpeed, before[VX], 0.02 * beltSpeed, "exit speed");
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, 1e-9, 1e-3})
  void compliantRollerGivesNoForceWithoutOverlap(final double clearance) {
    double gap = 0.140;
    CompliantIntakeRollerModel roller =
        new CompliantIntakeRollerModel(0.0254, gap, 2500.0, 0.8, 40.0);
    CompliantIntakeRollerModel.RollerContactResult contact =
        roller.evaluate(gap - clearance, 300.0, 1.0);
    assertFalse(contact.engaged());
    assertEquals(0.0, contact.normalCompressionForceNewtons());
    assertEquals(0.0, contact.tangentialDriveForceNewtons());
    assertEquals(0.0, contact.rollerReactionTorqueNewtonMeters());
  }

  // ---- Invariant 4: step size and momentum ----

  /** Returns the state of a ball 0.8 s after it was put on a belt that it leaves on the way. */
  private static double[] trajectoryEnd(final double startX, final double stepSeconds) {
    String scene = belt(-0.5, 0.5, -0.3, 0.3, BELT_SPEED) + ball(startX, 0.0, BALL_RADIUS, "");
    try (NativePhysicsBridge bridge = open(document(scene), -GRAVITY, stepSeconds, 1)) {
      bridge.step(0.8);
      return state(bridge, 0);
    }
  }

  /**
   * The ball leaves the belt somewhere within a step, which moves a single result by up to one step
   * of free fall. The mean over several start positions does not depend on that.
   */
  @Test
  void trajectoryConvergesAsTheStepGetsShorter() {
    int starts = 10;
    double spacing = 0.0021;
    double[] steps = {0.002, 0.001, 0.0005};
    double[] position = new double[steps.length];
    double[] velocity = new double[steps.length];
    double[] angle = new double[steps.length];
    for (int start = 0; start < starts; start++) {
      double[] reference = trajectoryEnd(start * spacing, 0.0000625);
      assertTrue(reference[X] > 0.5 && reference[VZ] < -0.5, "The ball must have left the belt");
      for (int i = 0; i < steps.length; i++) {
        double[] end = trajectoryEnd(start * spacing, steps[i]);
        double turned = Math.atan2(end[VZ], end[VX]) - Math.atan2(reference[VZ], reference[VX]);
        position[i] += square(end[X] - reference[X]) + square(end[Z] - reference[Z]);
        velocity[i] += square(end[VX] - reference[VX]) + square(end[VZ] - reference[VZ]);
        angle[i] += square(turned);
      }
    }
    assertConverges("position", position);
    assertConverges("velocity", velocity);
    assertConverges("angle", angle);
    assertTrue(Math.sqrt(position[0] / starts) < 0.003, "position error in m at 2 ms");
    assertTrue(Math.sqrt(velocity[0] / starts) < 0.010, "velocity error in m/s at 2 ms");
  }

  private static double square(final double value) {
    return value * value;
  }

  /** Checks errors at 2, 1 and 0.5 ms. A first order method gets 4 times better in total. */
  private static void assertConverges(final String name, final double[] squaredErrors) {
    String errors = name + " " + Arrays.toString(squaredErrors);
    assertTrue(squaredErrors[0] > squaredErrors[1], errors);
    assertTrue(squaredErrors[1] > squaredErrors[2], errors);
    assertTrue(Math.sqrt(squaredErrors[0] / squaredErrors[2]) > 2.5, errors);
  }

  /** A belt on a floating robot pushes the robot back as hard as it pushes the ball. */
  @Test
  void beltOnAFloatingRobotConservesMomentum() {
    double robotMass = 20.0;
    double[] half = {0.4, 0.3, 0.05};
    String robot =
        String.format(
            Locale.ROOT,
            "<body><freejoint/><geom type=\"box\" size=\"%.3f %.3f %.3f\" mass=\"%.3f\""
                + " surfacevel=\"4 0 0 0 0 0\"/></body>",
            half[0],
            half[1],
            half[2],
            robotMass);
    double[] robotInertia = new double[3];
    for (int axis = 0; axis < 3; axis++) {
      double b = half[(axis + 1) % 3];
      double c = half[(axis + 2) % 3];
      robotInertia[axis] = robotMass / 3.0 * (b * b + c * c);
    }
    double ballInertia = 0.4 * BALL_MASS * BALL_RADIUS * BALL_RADIUS;
    try (NativePhysicsBridge bridge =
        open(document(robot + ball(-0.2, 0.1, 0.14, "")), 0.0, KILOHERTZ, 1)) {
      bridge.setBodyVelocity(1, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0);
      double[] initial =
          momentum(state(bridge, 0), robotMass, robotInertia, state(bridge, 1), ballInertia);
      run(bridge, 300);
      double[] end =
          momentum(state(bridge, 0), robotMass, robotInertia, state(bridge, 1), ballInertia);
      assertTrue(state(bridge, 1)[VX] > 0.3, "The belt must drive the ball");
      assertTrue(state(bridge, 0)[VX] < -0.003, "The robot must recoil");
      for (int axis = 0; axis < 3; axis++) {
        assertEquals(initial[axis], end[axis], 1e-9, "linear momentum " + axis);
        assertEquals(initial[axis + 3], end[axis + 3], 1e-3, "angular momentum " + axis);
      }
    }
  }

  /** Returns linear, then angular momentum about the origin. The robot must be nearly level. */
  private static double[] momentum(
      final double[] robot,
      final double robotMass,
      final double[] robotInertia,
      final double[] ball,
      final double ballInertia) {
    double[] total = new double[6];
    for (int axis = 0; axis < 3; axis++) {
      int next = (axis + 1) % 3;
      int last = (axis + 2) % 3;
      total[axis] = robotMass * robot[VX + axis] + BALL_MASS * ball[VX + axis];
      total[axis + 3] =
          robotMass * (robot[next] * robot[VX + last] - robot[last] * robot[VX + next])
              + BALL_MASS * (ball[next] * ball[VX + last] - ball[last] * ball[VX + next])
              + robotInertia[axis] * robot[WX + axis]
              + ballInertia * ball[WX + axis];
    }
    return total;
  }

  // ---- Spindexer ----

  /** Turns a floor of radial capsules, each split into three segments, below a ring of balls. */
  @ParameterizedTest
  @CsvSource({"18, 9, 1.5", "18, 9, 6.0", "24, 12, 3.0", "28, 14, 3.0"})
  void spindexerCarriesEveryBallAroundWithoutJamming(
      final int spokes, final int balls, final double radiansPerSecond) {
    double tubeRadius = 0.45;
    double spokeRadius = 0.02;
    StringBuilder world = new StringBuilder();
    for (int i = 0; i < balls; i++) {
      // Between two spokes. The balls come first, so their body index is i.
      double angle = 2.0 * Math.PI * (i * (spokes / balls) + 0.5) / spokes;
      world.append(ball(0.3 * Math.cos(angle), 0.3 * Math.sin(angle), 0.07, ""));
    }
    world.append("<body><joint name=\"spin\" type=\"hinge\" axis=\"0 0 1\" armature=\"0.05\"/>");
    for (int i = 0; i < spokes; i++) {
      double cos = Math.cos(2.0 * Math.PI * i / spokes);
      double sin = Math.sin(2.0 * Math.PI * i / spokes);
      double[] ends = {0.16, 0.245, 0.33, 0.42};
      for (int k = 0; k < 3; k++) {
        world.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"capsule\" size=\"%.3f\" mass=\"0.02\" friction=\"0.8 0.005 0.0001\""
                    + " fromto=\"%.6f %.6f %.6f %.6f %.6f %.6f\"/>",
                spokeRadius,
                ends[k] * cos,
                ends[k] * sin,
                -spokeRadius,
                ends[k + 1] * cos,
                ends[k + 1] * sin,
                -spokeRadius));
      }
    }
    world.append("</body><geom type=\"cylinder\" size=\"0.12 0.15\" pos=\"0 0 0.1\"/>");
    int panels = 48;
    for (int i = 0; i < panels; i++) {
      double angle = 2.0 * Math.PI * i / panels;
      world.append(
          String.format(
              Locale.ROOT,
              "<geom type=\"box\" size=\"0.01 %.6f 0.15\" pos=\"%.6f %.6f 0.1\""
                  + " euler=\"0 0 %.6f\"/>",
              (tubeRadius + 0.02) * Math.tan(Math.PI / panels),
              (tubeRadius + 0.01) * Math.cos(angle),
              (tubeRadius + 0.01) * Math.sin(angle),
              angle));
    }
    String actuator = "<actuator><velocity joint=\"spin\" kv=\"5\"/></actuator>";
    try (NativePhysicsBridge bridge = open(document("", world.toString(), actuator))) {
      double[] lastAngle = new double[balls];
      double[] travel = new double[balls];
      for (int i = 0; i < balls; i++) {
        double[] start = state(bridge, i);
        lastAngle[i] = Math.atan2(start[Y], start[X]);
      }
      int spin = bridge.jointNames().indexOf("spin");
      for (int window = 0; window < 8; window++) {
        double rotorBefore = bridge.jointPosition(spin);
        double[] before = travel.clone();
        for (int step = 0; step < 500; step++) {
          double ramp = Math.min(1.0, (window * 500 + step) / 500.0);
          bridge.queueActuatorCommand(0, 0, ramp * radiansPerSecond, 12.0);
          bridge.step(KILOHERTZ);
          for (int i = 0; i < balls; i++) {
            double[] now = state(bridge, i);
            double angle = Math.atan2(now[Y], now[X]);
            travel[i] += Math.IEEEremainder(angle - lastAngle[i], 2.0 * Math.PI);
            lastAngle[i] = angle;
            // The walls are soft, and a ball pressed against them sinks in a little.
            assertTrue(
                Math.hypot(now[X], now[Y]) < tubeRadius - BALL_RADIUS + 0.008, "through the wall");
            assertTrue(now[Z] > 0.04 && now[Z] < 0.08, "height " + now[Z]);
          }
        }
        double rotorTravel = bridge.jointPosition(spin) - rotorBefore;
        if (window > 0) {
          assertTrue(rotorTravel > 0.3 * radiansPerSecond, "The rotor is blocked");
        }
        for (int i = 0; i < balls; i++) {
          assertEquals(rotorTravel, travel[i] - before[i], 0.05, "ball " + i + " lags the rotor");
        }
      }
      assertNoDroppedContacts(bridge);
    }
  }

  // ---- Bumper ride-up ----

  /**
   * Drives a robot with high bumpers against three balls in front of a wall, as FRC 3476 saw with
   * FUEL. The robot climbs on them, and has to come down level when it backs off.
   */
  @ParameterizedTest
  @ValueSource(doubles = {1.0, 2.5, 4.0})
  void robotThatRodeUpOnBallsLevelsOutAgain(final double speed) {
    double mass = 50.0;
    double bumperBottom = 0.11;
    StringBuilder world = new StringBuilder();
    world.append("<geom type=\"plane\" size=\"9 9 0.1\" condim=\"6\" ");
    world.append(SurfaceMaterial.FRC_CARPET.contactAttributes()).append("/>");
    world.append("<geom type=\"box\" pos=\"1.5 0 0.3\" size=\"0.05 1 0.3\"/>");
    world.append(
        String.format(
            Locale.ROOT,
            "<body><freejoint/><inertial pos=\"0 0 0.16\" mass=\"%.3f\" diaginertia=\"2.1 2.1 3.4\""
                + "/><geom type=\"box\" pos=\"0 0 %.3f\" size=\"0.42 0.42 0.065\""
                + " friction=\"0.5 0.005 0.0001\"/>",
            mass,
            bumperBottom + 0.065));
    for (double x : new double[] {-0.27, 0.27}) {
      for (double y : new double[] {-0.27, 0.27}) {
        world.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"sphere\" size=\"0.0508\" pos=\"%.3f %.3f 0.0508\" condim=\"1\""
                    + " priority=\"2\" solref=\"0.024 1\"/>",
                x,
                y));
      }
    }
    world.append("</body>");
    for (int i = -1; i <= 1; i++) {
      world.append(
          ball(0.62, 0.16 * i, BALL_RADIUS, SurfaceMaterial.FUEL_FOAM.contactAttributes()));
    }
    try (NativePhysicsBridge bridge = open(document(world.toString()))) {
      double highestTilt = 0.0;
      for (int step = 0; step < 5000; step++) {
        double[] robot = state(bridge, 0);
        highestTilt = Math.max(highestTilt, tiltDegrees(robot));
        assertTrue(robot[Z] > -0.005, "The robot sank into the floor: " + robot[Z]);
        for (int i = 1; i <= 3; i++) {
          double z = state(bridge, i)[Z];
          assertTrue(z > BALL_RADIUS - 0.005, "A ball sank into the floor: " + z);
        }
        double target = step < 2000 ? speed : step < 4000 ? -1.0 : 0.0;
        double force = Math.clamp(mass / 0.05 * (target - robot[VX]), -450.0, 450.0);
        bridge.setBodyWrench(0, force, 0.0, 0.0, 0.0, 0.0, 0.0);
        bridge.step(KILOHERTZ);
      }
      double[] end = state(bridge, 0);
      assertTrue(highestTilt > 4.0 && highestTilt < 15.0, "highest tilt " + highestTilt);
      assertEquals(0.0, tiltDegrees(end), 0.05, "tilt at the end");
      assertEquals(0.0, end[Z], 0.001, "height at the end");
      assertNoDroppedContacts(bridge);
    }
  }

  private static double tiltDegrees(final double[] state) {
    double up = 1.0 - 2.0 * (state[QX] * state[QX] + state[QY] * state[QY]);
    return Math.toDegrees(Math.acos(Math.min(1.0, up)));
  }

  // ---- Sleeping ----

  private static final String SLEEP = "<flag sleep=\"enable\"/>";
  private static final int SETTLE_STEPS = 2000;

  /** Returns boxes of 1 kg and 0.2 m, 1 m apart on a floor. */
  private static String boxes(final String option, final int count) {
    StringBuilder world = new StringBuilder("<geom type=\"plane\" size=\"20 20 0.1\"/>");
    for (int i = 0; i < count; i++) {
      world.append(
          String.format(
              Locale.ROOT,
              "<body pos=\"%d 0 0.1\"><freejoint/>"
                  + "<geom type=\"box\" size=\"0.1 0.1 0.1\" mass=\"1\"/></body>",
              i));
    }
    return document(option, world.toString(), "");
  }

  /** Nothing acts on the body, so only sleeping can stop it. */
  private static double[] driftBelowSleepTolerance(final String option) {
    String body =
        "<body gravcomp=\"1\"><freejoint/><geom type=\"sphere\" size=\"0.1\" mass=\"1\"/></body>";
    try (NativePhysicsBridge bridge = open(document(option, body, ""))) {
      bridge.setBodyVelocity(0, 1e-5, 0.0, 0.0, 0.0, 0.0, 0.0);
      run(bridge, 1000);
      return state(bridge, 0);
    }
  }

  @Test
  void sleepingIsOffUnlessTheSceneAsksForIt() {
    double[] byDefault = driftBelowSleepTolerance("");
    assertEquals(1e-5, byDefault[VX], 1e-15);
    assertEquals(1e-5, byDefault[X], 1e-12);
    assertArrayEquals(driftBelowSleepTolerance("<flag sleep=\"disable\"/>"), byDefault);

    double[] asleep = driftBelowSleepTolerance(SLEEP);
    assertEquals(0.0, asleep[VX], "With the flag, the body must fall asleep");
    assertTrue(asleep[X] < 1e-6, "x = " + asleep[X]);
  }

  @Test
  void sceneBuildersDoNotEnableSleeping() {
    assertFalse(MjcfSceneBuilder.named("scene").build().contains("sleep"));
    assertFalse(DeformableGamePieceMjcfBuilder.create().buildMjcf().contains("sleep"));
  }

  /** What a caller does to a body that may be asleep. */
  private enum Disturbance {
    LIFT {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        bridge.setBodyPose(0, 0.0, 3.0, 2.0, 1.0, 0.0, 0.0, 0.0, true);
      }
    },
    LIFT_BY_LESS_THAN_A_MILLIMETER {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        bridge.setBodyPose(0, 0.0, 0.0, 0.1005, 1.0, 0.0, 0.0, 0.0, true);
      }
    },
    LIFT_AND_KEEP_VELOCITY {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        bridge.setBodyPose(0, 0.0, 3.0, 2.0, 1.0, 0.0, 0.0, 0.0, false);
      }
    },
    LIFT_AND_READ_BEFORE_THE_STEP {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        LIFT.apply(bridge);
        // Reading a changed pose recomputes the kinematics, which must not use up the wake-up.
        assertEquals(2.0, state(bridge, 0)[Z]);
        assertEquals(2.0, bridge.readBodySnapshot(0).positionZMeters());
      }
    },
    THROW {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        bridge.setBodyVelocity(0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0);
      }
    },
    PUSH {
      @Override
      void apply(final NativePhysicsBridge bridge) {
        bridge.setBodyWrench(0, 0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
      }
    };

    abstract void apply(NativePhysicsBridge bridge);
  }

  @ParameterizedTest
  @EnumSource(Disturbance.class)
  void disturbedSleeperMovesLikeABodyThatNeverSlept(final Disturbance disturbance) {
    try (NativePhysicsBridge sleeping = open(boxes(SLEEP, 2));
        NativePhysicsBridge awake = open(boxes("", 2))) {
      run(sleeping, SETTLE_STEPS);
      run(awake, SETTLE_STEPS);
      assertAsleep(sleeping, 0);
      final double[] neighbor = state(sleeping, 1);

      disturbance.apply(sleeping);
      disturbance.apply(awake);
      for (int step = 0; step < 100; step++) {
        sleeping.step(KILOHERTZ);
        awake.step(KILOHERTZ);
        double[] expected = state(awake, 0);
        double[] actual = state(sleeping, 0);
        for (int i = 0; i < expected.length; i++) {
          // The sleeper stopped 6 micrometers before it was fully settled.
          double tolerance = i >= VX ? 2e-3 : 2e-5;
          assertEquals(expected[i], actual[i], tolerance, "value " + i + " at step " + step);
        }
      }
      assertArrayEquals(neighbor, state(sleeping, 1), "The other box must stay asleep");
    }
  }

  @Test
  void removingItsSupportWakesTheBodyOnTop() {
    try (NativePhysicsBridge bridge = open(boxes(SLEEP, 2))) {
      bridge.setBodyPose(1, 0.0, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0, true);
      run(bridge, SETTLE_STEPS);
      assertAsleep(bridge, 0);
      assertAsleep(bridge, 1);
      double top = state(bridge, 1)[Z];

      bridge.setBodyPose(0, 5.0, 5.0, 0.1, 1.0, 0.0, 0.0, 0.0, true);
      run(bridge, 100);
      double[] falling = state(bridge, 1);
      assertEquals(-GRAVITY * 0.1, falling[VZ], 1e-3);
      assertEquals(top - 0.5 * GRAVITY * 0.1 * 0.101, falling[Z], 1e-4);
    }
  }

  @Test
  void bodyFallsAsleepAgainAfterATeleport() {
    try (NativePhysicsBridge bridge = open(boxes(SLEEP, 1))) {
      for (int round = 0; round < 3; round++) {
        run(bridge, SETTLE_STEPS);
        assertAsleep(bridge, 0);
        bridge.setBodyPose(0, round, 1.0, 0.3, 1.0, 0.0, 0.0, 0.0, true);
        bridge.step(KILOHERTZ);
        assertEquals(-GRAVITY * KILOHERTZ, state(bridge, 0)[VZ], 1e-12);
      }
    }
  }

  /** Teleports sleeping boxes onto others, which once launched bodies with several threads. */
  @Test
  void wakingIsIdenticalForAnyNumberOfThreads() {
    double[] reference = stackByTeleport(1);
    for (int threads : new int[] {2, 4, 8}) {
      assertArrayEquals(reference, stackByTeleport(threads), threads + " threads");
    }
  }

  private static double[] stackByTeleport(final int threads) {
    int count = 24;
    double[] result = new double[count * NativePhysicsBridge.BODY_STATE_VALUES];
    double fastest = 0.0;
    try (NativePhysicsBridge bridge = open(boxes(SLEEP, count), -GRAVITY, KILOHERTZ, threads)) {
      run(bridge, 1000);
      for (int i = 0; i < count; i++) {
        assertAsleep(bridge, i);
      }
      for (int i = 0; i < count; i += 2) {
        bridge.setBodyPose(i, i + 1.0, 0.03, 0.35, 1.0, 0.0, 0.0, 0.0, true);
      }
      for (int step = 0; step < 1000; step++) {
        bridge.step(KILOHERTZ);
        for (int i = 0; i < count; i++) {
          double[] now = state(bridge, i);
          fastest = Math.max(fastest, Math.hypot(Math.hypot(now[VX], now[VY]), now[VZ]));
          if (step == 999) {
            System.arraycopy(now, 0, result, i * now.length, now.length);
          }
        }
      }
      assertNoDroppedContacts(bridge);
    }
    // The boxes drop by 5 cm. Anything faster than that fall got a push from nowhere.
    assertTrue(fastest < 1.05 * Math.sqrt(2.0 * GRAVITY * 0.05), "fastest box " + fastest);
    return result;
  }

  /** Only a body at rest to the last bit is asleep. An awake one keeps a residual velocity. */
  private static void assertAsleep(final NativePhysicsBridge bridge, final int body) {
    double[] now = state(bridge, body);
    double[] velocity = Arrays.copyOfRange(now, VX, WZ + 1);
    assertArrayEquals(new double[6], velocity, "Body " + body + " must be asleep");
  }
}
