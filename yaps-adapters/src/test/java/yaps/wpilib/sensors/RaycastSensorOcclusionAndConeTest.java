// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import com.sun.management.ThreadMXBean;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.field.AllianceColor;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.nativebridge.RaycastBatch;
import yaps.wpilib.sensors.SimGamePieceColorSensor.GamePieceSlot;

/**
 * Checks occlusion, self-hits, piece identification and the cone of the raycast sensors against
 * distances worked out by hand.
 */
final class RaycastSensorOcclusionAndConeTest {

  private static final double TOLERANCE = 1.0e-9;
  private static final double BALL_RADIUS = 0.075;
  private static final double CHASSIS_Z = 1.0;

  /** Where the pieces wait until a test needs them. */
  private static final double FAR_AWAY = -40.0;

  /**
   * The sensors sit inside the solid chassis, so without the exclusion every ray would hit it. The
   * inner face of the wall is at x = 2.9 and the floor at z = 0.
   */
  private static final String SCENE =
      """
      <mujoco>
        <worldbody>
          <geom name="floor" type="plane" size="50 50 0.1"/>
          <geom name="wall" type="box" pos="3 0 1" size="0.1 5 1"/>
          <body name="chassis" pos="0 0 1">
            <freejoint/>
            <geom name="frame" type="box" size="0.4 0.4 0.1" mass="40"/>
            <body name="arm" pos="0 0 0.6">
              <joint name="arm" type="slide" axis="0 0 1"/>
              <geom name="arm" type="box" size="0.02 0.02 0.1" mass="1"/>
            </body>
          </body>
          <body name="red_ball" pos="-40 0 5"><freejoint/>
            <geom type="sphere" size="0.075" mass="0.2"/></body>
          <body name="blue_ball" pos="-40 2 5"><freejoint/>
            <geom type="sphere" size="0.075" mass="0.2"/></body>
          <body name="plain_ball" pos="-40 4 5"><freejoint/>
            <geom type="sphere" size="0.075" mass="0.2"/></body>
        </worldbody>
      </mujoco>
      """;

  /** The rings of the cone need no native library. */
  @Nested
  final class ConeDirections {

    @ParameterizedTest
    @CsvSource({"0, 1", "1, 7", "3, 37", "32, 3169"})
    void everyRingAddsSixMoreRaysThanTheLast(final int rings, final int expected) {
      assertEquals(expected, SimConicalRangeSensor.coneDirections(0.5, rings).length);
    }

    @Test
    void theRaysAreUnitVectorsThatReachTheEdgeOfTheConeAndNotFurther() {
      double halfAngle = Math.toRadians(13.5);
      double widest = 0.0;
      for (Translation3d ray : SimConicalRangeSensor.coneDirections(2.0 * halfAngle, 3)) {
        assertEquals(1.0, ray.getNorm(), TOLERANCE);
        widest = Math.max(widest, Math.atan2(Math.hypot(ray.getY(), ray.getZ()), ray.getX()));
      }
      assertEquals(halfAngle, widest, TOLERANCE);
    }

    @Test
    void impossibleConesAreRejected() {
      for (double angle : new double[] {-0.1, Math.PI, Double.NaN}) {
        assertThrows(
            IllegalArgumentException.class, () -> SimConicalRangeSensor.coneDirections(angle, 1));
      }
      for (int rings : new int[] {-1, 33}) {
        assertThrows(
            IllegalArgumentException.class, () -> SimConicalRangeSensor.coneDirections(0.5, rings));
      }
    }
  }

  /** Everything that casts real rays. */
  @Nested
  final class InAScene {

    private NativePhysicsBridge bridge;

    @BeforeEach
    void loadScene() {
      bridge = openMujoco();
      bridge.loadMjcf(SCENE);
    }

    @AfterEach
    void closeBridge() {
      if (bridge != null) {
        bridge.close();
      }
    }

    private void place(final String body, final double x, final double y, final double z) {
      place(body, x, y, z, Rotation3d.ZERO);
    }

    private void place(
        final String body,
        final double x,
        final double y,
        final double z,
        final Rotation3d rotation) {
      Quaternion q = rotation.getQuaternion();
      int index = bridge.bodyNames().indexOf(body);
      bridge.setBodyPose(index, x, y, z, q.getW(), q.getX(), q.getY(), q.getZ(), true);
    }

    private void remove(final String body) {
      place(body, FAR_AWAY, 2.0 * bridge.bodyNames().indexOf(body), 5.0);
    }

    /** A beam across the intake, in front of the chassis and along its Y axis. */
    private SimBeamBreak intakeBeam() {
      return new SimBeamBreak(
          bridge, "chassis", new Translation3d(0.6, 0.3, 0.0), new Translation3d(0.6, -0.3, 0.0));
    }

    private static boolean isBlocked(final SimBeamBreak beam) {
      beam.update();
      return beam.isBlocked();
    }

    // ---- Beam break ----

    @Test
    void theBeamStaysBlockedUntilTheLastOfSeveralBallsLeaves() {
      SimBeamBreak beam = intakeBeam();
      assertFalse(beam.isBlocked(), "before the first update");
      assertFalse(isBlocked(beam));

      place("red_ball", 0.6, 0.15, CHASSIS_Z);
      place("blue_ball", 0.6, 0.0, CHASSIS_Z);
      place("plain_ball", 0.6, -0.15, CHASSIS_Z);
      assertTrue(isBlocked(beam));
      remove("red_ball");
      assertTrue(isBlocked(beam));
      remove("plain_ball");
      assertTrue(isBlocked(beam), "the middle ball is still there");
      remove("blue_ball");
      assertFalse(isBlocked(beam));
    }

    @Test
    void onlyABallThatReachesTheBeamBlocksIt() {
      SimBeamBreak beam = intakeBeam();
      place("red_ball", 0.6 + BALL_RADIUS + 1.0e-4, 0.0, CHASSIS_Z);
      place("blue_ball", 0.6 - BALL_RADIUS - 1.0e-4, 0.1, CHASSIS_Z);
      assertFalse(isBlocked(beam), "two balls that leave a gap for the beam");
      place("red_ball", 0.6 + BALL_RADIUS - 1.0e-4, 0.0, CHASSIS_Z);
      assertTrue(isBlocked(beam));
    }

    @Test
    void ballsBehindTheEmitterOrTheReceiverDoNotCount() {
      SimBeamBreak beam = intakeBeam();
      place("red_ball", 0.6, 0.3 + BALL_RADIUS + 1.0e-4, CHASSIS_Z);
      place("blue_ball", 0.6, -0.3 - BALL_RADIUS - 1.0e-4, CHASSIS_Z);
      assertFalse(isBlocked(beam));
      place("blue_ball", 0.6, -0.3 - BALL_RADIUS + 1.0e-4, CHASSIS_Z);
      assertTrue(isBlocked(beam), "the ball reaches the receiver");
    }

    @Test
    void aBallThatTouchesTheEmitterBlocksTheBeam() {
      SimBeamBreak beam = intakeBeam();
      place("red_ball", 0.6, 0.3, CHASSIS_Z);
      assertTrue(isBlocked(beam));
    }

    @Test
    void theBeamTurnsWithTheChassis() {
      SimBeamBreak beam = intakeBeam();
      place("red_ball", 0.0, 0.6, CHASSIS_Z);
      assertFalse(isBlocked(beam));
      place("chassis", 0.0, 0.0, CHASSIS_Z, new Rotation3d(0.0, 0.0, Math.PI / 2.0));
      assertTrue(isBlocked(beam));
      place("chassis", 0.0, 1.0, CHASSIS_Z, new Rotation3d(0.0, 0.0, Math.PI / 2.0));
      assertFalse(isBlocked(beam));
    }

    // ---- Self-hits ----

    @Test
    void theChassisThatCarriesTheBeamDoesNotBlockIt() {
      Translation3d emitter = new Translation3d(0.0, 0.3, 0.0);
      Translation3d receiver = new Translation3d(0.0, -0.9, 0.0);
      SimBeamBreak beam = new SimBeamBreak(bridge, "chassis", emitter, receiver);
      assertFalse(isBlocked(beam));

      // The same ray without the exclusion ends at the side of the chassis.
      RaycastBatch plainRay = bridge.createRaycastBatch(1);
      plainRay.setRay(0, 0.0, 0.3, CHASSIS_Z, 0.0, -1.0, 0.0, 1.2);
      bridge.castRays(plainRay);
      assertEquals(bridge.bodyNames().indexOf("chassis"), plainRay.hitBodyIndex(0));
      assertEquals(0.7, plainRay.distanceMeters(0), TOLERANCE);

      place("red_ball", 0.0, 0.0, CHASSIS_Z);
      assertTrue(isBlocked(beam), "a ball inside the chassis");
    }

    @Test
    void anArmOnTheChassisStillBlocksTheBeam() {
      SimBeamBreak beam =
          new SimBeamBreak(
              bridge,
              "chassis",
              new Translation3d(0.0, 0.3, 0.6),
              new Translation3d(0.0, -0.3, 0.6));
      assertTrue(isBlocked(beam));
    }

    @Test
    void allSensorsLookThroughTheirOwnChassis() {
      SimConicalRangeSensor range =
          new SimConicalRangeSensor(
              bridge, "chassis", Transform3d.ZERO, Degrees.of(0.0), Meters.of(5.0));
      range.update();
      assertEquals(2.9, range.getDistanceMeters(), TOLERANCE);

      place("red_ball", 0.2, 0.0, CHASSIS_Z);
      SimGamePieceColorSensor color = colorSensor(1.0);
      color.update();
      assertEquals(Optional.of(AllianceColor.RED), color.getColor());
    }

    // ---- Game piece slots ----

    /** Slot 0 is blue and slot 1 is red, which is not the order of the bodies. */
    private SimGamePieceColorSensor colorSensor(final double rangeMeters) {
      return new SimGamePieceColorSensor(
          bridge,
          "chassis",
          Transform3d.ZERO,
          Meters.of(rangeMeters),
          List.of(
              new GamePieceSlot("blue_ball", AllianceColor.BLUE),
              new GamePieceSlot("red_ball", AllianceColor.RED)));
    }

    private static void assertSees(
        final SimGamePieceColorSensor sensor, final int slot, final AllianceColor color) {
      sensor.update();
      assertEquals(slot, sensor.getSlot());
      assertEquals(Optional.of(color), sensor.getColor());
    }

    private static void assertSeesNothing(final SimGamePieceColorSensor sensor) {
      sensor.update();
      assertEquals(-1, sensor.getSlot());
      assertEquals(Optional.empty(), sensor.getColor());
    }

    @Test
    void theNearestPieceGivesTheSlotAndTheColor() {
      SimGamePieceColorSensor sensor = colorSensor(2.0);
      assertSeesNothing(sensor);
      place("red_ball", 1.0, 0.0, CHASSIS_Z);
      assertSees(sensor, 1, AllianceColor.RED);
      place("blue_ball", 0.7, 0.0, CHASSIS_Z);
      assertSees(sensor, 0, AllianceColor.BLUE);
      place("red_ball", 0.5, 0.0, CHASSIS_Z);
      assertSees(sensor, 1, AllianceColor.RED);
      remove("red_ball");
      assertSees(sensor, 0, AllianceColor.BLUE);
    }

    @Test
    void anUnknownBodyOrAWallHidesThePiece() {
      SimGamePieceColorSensor sensor = colorSensor(5.0);
      place("red_ball", 1.0, 0.0, CHASSIS_Z);
      place("plain_ball", 0.6, 0.0, CHASSIS_Z);
      assertSeesNothing(sensor);
      remove("plain_ball");
      assertSees(sensor, 1, AllianceColor.RED);
      place("red_ball", 3.5, 0.0, CHASSIS_Z);
      assertSeesNothing(sensor);
    }

    @Test
    void aPieceOutOfRangeHasNoColor() {
      SimGamePieceColorSensor sensor = colorSensor(0.5);
      place("blue_ball", 0.5 + BALL_RADIUS + 1.0e-4, 0.0, CHASSIS_Z);
      assertSeesNothing(sensor);
      place("blue_ball", 0.5 + BALL_RADIUS - 1.0e-4, 0.0, CHASSIS_Z);
      assertSees(sensor, 0, AllianceColor.BLUE);
    }

    // ---- Cone ----

    private SimConicalRangeSensor downwardCone(
        final double fieldOfViewDegrees, final double range) {
      return new SimConicalRangeSensor(
          bridge,
          "chassis",
          new Transform3d(Translation3d.ZERO, new Rotation3d(0.0, Math.PI / 2.0, 0.0)),
          Degrees.of(fieldOfViewDegrees),
          Meters.of(range));
    }

    private static void assertMeasures(final SimConicalRangeSensor sensor, final double meters) {
      sensor.update();
      assertTrue(sensor.isTargetDetected());
      assertEquals(meters, sensor.getDistanceMeters(), TOLERANCE);
    }

    /**
     * On a chassis that rolls by more than half the cone, the ray at the lower edge is the shortest
     * one. A single ray would measure {@code 1 / cos(roll)}.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-40.0, -20.0, 20.0, 40.0})
    void aTiltedConeMeasuresAlongTheRayThatReachesTheFloorFirst(final double rollDegrees) {
      double roll = Math.toRadians(rollDegrees);
      place("chassis", 0.0, 0.0, CHASSIS_Z, new Rotation3d(roll, 0.0, 0.0));
      assertMeasures(downwardCone(0.0, 5.0), 1.0 / Math.cos(roll));
      double edge = Math.toRadians(Math.abs(rollDegrees) - 13.5);
      assertMeasures(downwardCone(27.0, 5.0), 1.0 / Math.cos(edge));
    }

    @Test
    void aTiltInsideTheConeStillGivesTheHeight() {
      // The three rings of this cone are 4.5 degrees apart, so one ray points straight down.
      SimConicalRangeSensor cone = downwardCone(27.0, 5.0);
      for (double roll : new double[] {0.0, 4.5, -9.0, 13.5}) {
        place("chassis", 0.0, 0.0, CHASSIS_Z, new Rotation3d(Math.toRadians(roll), 0.0, 0.0));
        assertMeasures(cone, 1.0);
      }
    }

    @Test
    void theEdgeOfTheConeCanBeTheOnlyPartThatHits() {
      place("chassis", 0.0, 0.0, CHASSIS_Z, new Rotation3d(Math.toRadians(40.0), 0.0, 0.0));
      // The edge ray needs 1.118 m to the floor and the middle ray 1.305 m.
      SimConicalRangeSensor cone = downwardCone(27.0, 1.2);
      assertMeasures(cone, 1.0 / Math.cos(Math.toRadians(26.5)));

      SimConicalRangeSensor shortCone = downwardCone(27.0, 1.1);
      shortCone.update();
      assertFalse(shortCone.isTargetDetected());
      assertEquals(1.1, shortCone.getDistanceMeters(), 0.0);
    }

    @Test
    void aBallBesideTheAxisIsNearerThanTheWall() {
      SimConicalRangeSensor cone =
          new SimConicalRangeSensor(
              bridge, "chassis", Transform3d.ZERO, Degrees.of(30.0), Meters.of(5.0));
      SimConicalRangeSensor singleRay =
          new SimConicalRangeSensor(
              bridge, "chassis", Transform3d.ZERO, Degrees.of(30.0), Meters.of(5.0), 0);
      assertMeasures(cone, 2.9);

      // The ball is centered on the outermost ring, where a ray runs in the XY plane.
      double edge = Math.toRadians(15.0);
      place("red_ball", 1.5 * Math.cos(edge), 1.5 * Math.sin(edge), CHASSIS_Z);
      assertMeasures(cone, 1.5 - BALL_RADIUS);
      assertMeasures(singleRay, 2.9);

      place("blue_ball", 1.0, 0.0, CHASSIS_Z);
      assertMeasures(cone, 1.0 - BALL_RADIUS);
      place("blue_ball", 2.0, 0.0, CHASSIS_Z);
      assertMeasures(cone, 1.5 - BALL_RADIUS);
    }

    // ---- Setup mistakes and cost ----

    @Test
    void setupMistakesAreRejected() {
      Translation3d point = new Translation3d(0.1, 0.0, 0.0);
      String message =
          String.valueOf(
              assertThrows(
                      IllegalArgumentException.class,
                      () -> new SimBeamBreak(bridge, "chasis", Translation3d.ZERO, point))
                  .getMessage());
      assertTrue(message.contains("'chasis'"), message);
      assertThrows(
          IllegalArgumentException.class, () -> new SimBeamBreak(bridge, "chassis", point, point));
      assertThrows(
          IllegalArgumentException.class,
          () ->
              new SimBeamBreak(bridge, "chassis", point, new Translation3d(Double.NaN, 0.0, 0.0)));
      assertThrows(IllegalArgumentException.class, () -> colorSensor(0.0));
      assertThrows(IllegalArgumentException.class, () -> downwardCone(27.0, -1.0));
      GamePieceSlot red = new GamePieceSlot("red_ball", AllianceColor.RED);
      assertThrows(
          IllegalArgumentException.class,
          () ->
              new SimGamePieceColorSensor(
                  bridge, "chassis", Transform3d.ZERO, Meters.of(1.0), List.of(red, red)));
    }

    @Test
    void updatesDoNotAllocate() {
      SimBeamBreak beam = intakeBeam();
      SimGamePieceColorSensor color = colorSensor(2.0);
      SimConicalRangeSensor cone = downwardCone(27.0, 5.0);
      ThreadMXBean threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();
      long least = Long.MAX_VALUE;
      // The first windows also count what the JVM allocates until the code is compiled.
      for (int window = 0; window < 200 && least > 0L; window++) {
        long before = threads.getCurrentThreadAllocatedBytes();
        for (int i = 0; i < 400; i++) {
          beam.update();
          color.update();
          cone.update();
        }
        least = Math.min(least, threads.getCurrentThreadAllocatedBytes() - before);
      }
      assertEquals(0L, least);
    }
  }

  private static NativePhysicsBridge openMujoco() {
    String configured = System.getProperty("yaps.native.library", "");
    Path library =
        configured.isBlank()
            ? Path.of("../yaps-native/build", System.mapLibraryName("yaps_native"))
            : Path.of(configured);
    Assumptions.assumeTrue(
        Files.isRegularFile(library), () -> "yaps_native not found, skipping: " + library);
    NativePhysicsBridge bridge = NativePhysicsBridge.open(library, new PhysicsKernelConfig());
    if (!bridge.isMujocoEnabled()) {
      bridge.close();
      Assumptions.abort("MuJoCo backend not enabled in native lib");
    }
    return bridge;
  }
}
