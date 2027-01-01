// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Round trips between the Blue corner frame and the other {@link FieldOrigin} frames.
 *
 * <p>Poses go out through {@link AdvantageScopePoseBridge} and come back through {@link
 * FieldFrame}. Velocities only have the way in, which for a half turn is also the way out.
 */
@SuppressWarnings("deprecation") // Wraps the engine.
final class YapsFieldOriginRoundTripTest {

  private static final long SEED = 0x59415053_3D3DL;
  private static final int TRIALS = 500;
  private static final double TOLERANCE = 1.0e-9;
  private static final int ROBOTS = 6;

  /** Size of the field pack "rebuilt". */
  private static final double LENGTH = 16.54;

  private static final double WIDTH = 8.07;

  private static TelemetryPose outbound(
      final AdvantageScopePoseBridge bridge, final FieldOrigin origin, final TelemetryPose blue) {
    return switch (origin) {
      case BLUE -> blue;
      case CENTER -> bridge.toCenterOrigin(blue);
      case CENTER_RED -> bridge.toCenterRed(blue);
    };
  }

  /** A pose anywhere on the field, tilted as well as turned. */
  private static Pose3d randomPose(
      final SplittableRandom random, final double length, final double width) {
    return new Pose3d(
        random.nextDouble(0.0, length),
        random.nextDouble(0.0, width),
        random.nextDouble(0.0, 2.0),
        new Rotation3d(
            random.nextDouble(-Math.PI, Math.PI),
            random.nextDouble(-1.4, 1.4),
            random.nextDouble(-Math.PI, Math.PI)));
  }

  private static TelemetryPose telemetry(final Pose3d pose) {
    var q = pose.getRotation().getQuaternion();
    return new TelemetryPose(
        pose.getX(), pose.getY(), pose.getZ(), q.getW(), q.getX(), q.getY(), q.getZ());
  }

  private static AerodynamicVector randomVector(final SplittableRandom random) {
    return new AerodynamicVector(
        random.nextDouble(-20.0, 20.0),
        random.nextDouble(-20.0, 20.0),
        random.nextDouble(-20.0, 20.0));
  }

  /** Body axes as columns. Equal matrices mean equal orientations, whatever the quaternion sign. */
  private static double[][] matrix(final TelemetryPose pose) {
    double w = pose.qw();
    double x = pose.qx();
    double y = pose.qy();
    double z = pose.qz();
    return new double[][] {
      {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
      {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
      {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}
    };
  }

  private static double determinant(final double[][] matrix) {
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
  }

  private static double wrapped(final double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }

  private static double yaw(final TelemetryPose pose) {
    double[][] rotation = matrix(pose);
    return Math.atan2(rotation[1][0], rotation[0][0]);
  }

  private static void assertSamePose(
      final TelemetryPose expected, final TelemetryPose actual, final String label) {
    assertEquals(expected.xMeters(), actual.xMeters(), TOLERANCE, label + " x");
    assertEquals(expected.yMeters(), actual.yMeters(), TOLERANCE, label + " y");
    assertEquals(expected.zMeters(), actual.zMeters(), TOLERANCE, label + " z");
    double[][] expectedRotation = matrix(expected);
    double[][] actualRotation = matrix(actual);
    for (int row = 0; row < 3; row++) {
      assertArrayEquals(
          expectedRotation[row], actualRotation[row], TOLERANCE, label + " rotation row " + row);
    }
  }

  private static void assertVector(
      final AerodynamicVector expected, final AerodynamicVector actual, final String label) {
    assertEquals(expected.x(), actual.x(), TOLERANCE, label + " x");
    assertEquals(expected.y(), actual.y(), TOLERANCE, label + " y");
    assertEquals(expected.z(), actual.z(), TOLERANCE, label + " z");
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void posesSurviveTheRoundTripInBothDirections(final FieldOrigin origin) {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      double length = random.nextDouble(10.0, 20.0);
      double width = random.nextDouble(5.0, 9.5);
      AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(length, width);
      FieldFrame frame = FieldFrame.of(origin, length, width);
      Pose3d pose = randomPose(random, length, width);
      String label = origin + " trial " + i + ": " + pose;

      // Blue, out, and back.
      TelemetryPose blue = telemetry(pose);
      assertSamePose(blue, frame.toBlue(outbound(bridge, origin, blue).toPose3d()), label);

      // The same numbers read as a pose of the other frame, in, and back.
      assertSamePose(blue, outbound(bridge, origin, frame.toBlue(pose)), label);
    }
  }

  /** CENTER is left out, because moving the origin is not its own inverse. */
  @Test
  void theHalfTurnsAreInvolutions() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      double length = random.nextDouble(10.0, 20.0);
      double width = random.nextDouble(5.0, 9.5);
      AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(length, width);
      FieldFrame frame = FieldFrame.of(FieldOrigin.CENTER_RED, length, width);
      TelemetryPose blue = telemetry(randomPose(random, length, width));
      String label = "trial " + i + ": " + blue;

      assertSamePose(blue, bridge.toCenterRed(bridge.toCenterRed(blue)), label);
      assertSamePose(blue, bridge.toRedAllianceFrame(bridge.toRedAllianceFrame(blue)), label);
      assertSamePose(blue, frame.toBlue(frame.toBlue(blue.toPose3d()).toPose3d()), label);
    }
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void yawAgreesWithTheQuaternionAndComesBack(final FieldOrigin origin) {
    SplittableRandom random = new SplittableRandom(SEED);
    AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(LENGTH, WIDTH);
    FieldFrame frame = FieldFrame.of(origin, LENGTH, WIDTH);
    double turn = origin == FieldOrigin.CENTER_RED ? Math.PI : 0.0;
    for (int i = 0; i < TRIALS; i++) {
      Pose3d pose = randomPose(random, LENGTH, WIDTH);
      double heading = yaw(telemetry(pose));
      TelemetryPose blue = frame.toBlue(pose);
      String label = origin + " trial " + i + ": " + pose;

      assertEquals(0.0, wrapped(yaw(blue) - heading - turn), TOLERANCE, label);
      assertEquals(0.0, wrapped(frame.toBlueYaw(heading) - yaw(blue)), TOLERANCE, label);
      assertEquals(0.0, wrapped(yaw(outbound(bridge, origin, blue)) - heading), TOLERANCE, label);
    }
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void linearAndAngularVelocitiesComeBack(final FieldOrigin origin) {
    SplittableRandom random = new SplittableRandom(SEED);
    FieldFrame frame = FieldFrame.of(origin, LENGTH, WIDTH);
    AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(LENGTH, WIDTH);
    double sign = origin == FieldOrigin.CENTER_RED ? -1.0 : 1.0;
    for (int i = 0; i < TRIALS; i++) {
      AerodynamicVector position = randomVector(random);
      AerodynamicVector velocity = randomVector(random);
      AerodynamicVector spin = randomVector(random);
      String label = origin + " trial " + i;

      ProjectileFlightState blue =
          frame.toBlue(new ProjectileFlightState(position, velocity, spin));
      assertVector(
          new AerodynamicVector(sign * velocity.x(), sign * velocity.y(), velocity.z()),
          blue.velocityMetersPerSecond(),
          label + " velocity");
      assertVector(
          new AerodynamicVector(sign * spin.x(), sign * spin.y(), spin.z()),
          blue.angularVelocityRadPerSec(),
          label + " spin");

      // A velocity turns with its frame but does not move with the origin, so a second turn undoes
      // the first for every origin.
      ProjectileFlightState again = frame.toBlue(blue);
      assertVector(velocity, again.velocityMetersPerSecond(), label + " velocity back");
      assertVector(spin, again.angularVelocityRadPerSec(), label + " spin back");

      // The velocity also has to match how the converted position moves.
      double seconds = 0.5;
      TelemetryPose start = telemetry(new Pose3d(1.0, 2.0, 0.5, Rotation3d.ZERO));
      TelemetryPose end =
          new TelemetryPose(
              start.xMeters() + seconds * blue.velocityMetersPerSecond().x(),
              start.yMeters() + seconds * blue.velocityMetersPerSecond().y(),
              start.zMeters() + seconds * blue.velocityMetersPerSecond().z(),
              1.0,
              0.0,
              0.0,
              0.0);
      TelemetryPose seenStart = outbound(bridge, origin, start);
      TelemetryPose seenEnd = outbound(bridge, origin, end);
      assertVector(
          velocity,
          new AerodynamicVector(
              (seenEnd.xMeters() - seenStart.xMeters()) / seconds,
              (seenEnd.yMeters() - seenStart.yMeters()) / seconds,
              (seenEnd.zMeters() - seenStart.zMeters()) / seconds),
          label + " moved");
    }
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void bothDirectionsKeepTheFrameRightHanded(final FieldOrigin origin) {
    AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(LENGTH, WIDTH);
    FieldFrame frame = FieldFrame.of(origin, LENGTH, WIDTH);
    double[][] in = new double[3][3];
    double[][] out = new double[3][3];
    Pose3d none = new Pose3d(0.0, 0.0, 0.0, Rotation3d.ZERO);
    TelemetryPose zero = telemetry(none);
    TelemetryPose inZero = frame.toBlue(none);
    TelemetryPose outZero = outbound(bridge, origin, zero);
    for (int axis = 0; axis < 3; axis++) {
      Pose3d unit =
          new Pose3d(axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0, Rotation3d.ZERO);
      TelemetryPose inUnit = frame.toBlue(unit);
      TelemetryPose outUnit = outbound(bridge, origin, telemetry(unit));
      in[0][axis] = inUnit.xMeters() - inZero.xMeters();
      in[1][axis] = inUnit.yMeters() - inZero.yMeters();
      in[2][axis] = inUnit.zMeters() - inZero.zMeters();
      out[0][axis] = outUnit.xMeters() - outZero.xMeters();
      out[1][axis] = outUnit.yMeters() - outZero.yMeters();
      out[2][axis] = outUnit.zMeters() - outZero.zMeters();
    }
    assertEquals(1.0, determinant(in), TOLERANCE, origin + " in");
    assertEquals(1.0, determinant(out), TOLERANCE, origin + " out");

    // The body axes of a converted orientation stay right-handed too.
    Pose3d tilted = new Pose3d(1.0, 2.0, 0.5, new Rotation3d(0.3, -0.6, 2.0));
    assertEquals(1.0, determinant(matrix(frame.toBlue(tilted))), TOLERANCE);
    assertEquals(1.0, determinant(matrix(outbound(bridge, origin, telemetry(tilted)))), TOLERANCE);
  }

  private static SimWorldConfig sixRobots(final FieldOrigin origin) {
    return new SimWorldConfig(new RobotSimConfig())
        .withSeasonField("rebuilt")
        .withRobotCount(ROBOTS)
        .withFieldOrigin(origin);
  }

  private static List<TelemetryPose> enginePoses(final YapsWorld engine) {
    List<TelemetryPose> poses = new ArrayList<>(ROBOTS);
    for (int robot = 0; robot < ROBOTS; robot++) {
      poses.add(engine.robotPoseBlueOrigin(robot));
    }
    return poses;
  }

  private static Pose3d place(final int robot, final double yawRad) {
    return new Pose3d(
        1.5 + 2.5 * robot, 1.0 + 1.2 * robot, 0.1, new Rotation3d(0.0, 0.0, yawRad + robot));
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void sixRobotsKeepTheirOwnOffsets(final FieldOrigin origin) {
    WorldSetup setup = sixRobots(origin).withHeadless(true).toWorldSetup();
    FieldFrame frame = setup.fieldFrame(origin);
    try (YapsWorld engine = YapsWorld.openHeadless(setup)) {
      assertEquals(ROBOTS, engine.robotCount());
      for (int robot = 0; robot < ROBOTS; robot++) {
        Pose3d pose = place(robot, 0.2);
        engine.setRobotPose(
            robot,
            frame.toBlueX(pose.getX()),
            frame.toBlueY(pose.getY()),
            pose.getZ(),
            frame.toBlueYaw(pose.getRotation().getZ()),
            true);
      }
      List<TelemetryPose> before = enginePoses(engine);

      for (int robot = 0; robot < ROBOTS; robot++) {
        assertSamePose(
            telemetry(place(robot, 0.2)),
            telemetry(engine.fromBlueOrigin(before.get(robot), origin).toPose3d()),
            origin + " robot " + robot);
      }
      // Reading from every origin changes nothing.
      for (FieldOrigin other : FieldOrigin.values()) {
        for (TelemetryPose pose : before) {
          engine.fromBlueOrigin(pose, other);
        }
      }
      assertEquals(before, enginePoses(engine));

      // Moving one robot leaves the other five exactly where they were.
      for (int moved = 0; moved < ROBOTS; moved++) {
        List<TelemetryPose> old = enginePoses(engine);
        engine.setRobotPose(moved, frame.toBlueX(0.5), frame.toBlueY(0.25 * moved), 0.1, 0.0, true);
        for (int robot = 0; robot < ROBOTS; robot++) {
          if (robot != moved) {
            assertEquals(old.get(robot), engine.robotPoseBlueOrigin(robot), "robot " + robot);
          }
        }
      }
    }
  }

  /** Needs MuJoCo. The same six physical commands, given from two origins. */
  @Test
  void sixDrivingRobotsMoveTheSameFromBothOrigins() {
    var library = NativeLibraryTestSupport.requireMujoco();
    try (SimWorld blue =
            new SimWorld(sixRobots(FieldOrigin.BLUE).withNativeRequired(true), library);
        SimWorld red =
            new SimWorld(sixRobots(FieldOrigin.CENTER_RED).withNativeRequired(true), library)) {
      for (int robot = 0; robot < ROBOTS; robot++) {
        double vx = robot < ROBOTS / 2 ? 1.0 : -1.0;
        double vy = 0.2 * robot - 0.5;
        double omega = 0.1 * robot - 0.25;
        blue.getRobot(robot).setFieldRelativeChassisSpeeds(new ChassisVelocities(vx, vy, omega));
        red.getRobot(robot).setFieldRelativeChassisSpeeds(new ChassisVelocities(-vx, -vy, omega));
      }
      List<Pose3d> start = blue.getRobotPoses(FieldOrigin.BLUE);
      for (int period = 0; period < 25; period++) {
        blue.simIterate();
        red.simIterate();
        for (int robot = 0; robot < ROBOTS; robot++) {
          assertSamePose(
              telemetry(blue.getRobot(robot).getSimPose3d(FieldOrigin.CENTER_RED)),
              telemetry(red.getRobot(robot).getSimPose3d()),
              "period " + period + " robot " + robot);
        }
      }
      double moved =
          start
              .get(0)
              .getTranslation()
              .getDistance(blue.getRobotPoses(FieldOrigin.BLUE).get(0).getTranslation());
      assertTrue(moved > 0.05, "moved " + moved);
    }
  }
}
