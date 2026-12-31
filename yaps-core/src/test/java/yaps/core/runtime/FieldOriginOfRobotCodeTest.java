// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Voltage;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/**
 * Covers the frame in which robot code talks to a {@link SimWorld}.
 *
 * <p>The 2026 field is 16.54048 m by 8.06958 m. Its center is 8.27024 m and 4.03479 m from the blue
 * corner.
 */
final class FieldOriginOfRobotCodeTest {

  private static final double MIDDLE_X = 8.27024;
  private static final double MIDDLE_Y = 4.03479;

  private static final double TOLERANCE = 1.0e-9;

  /** Contact and friction may round differently in a turned frame, but only by this much. */
  private static final double SIMULATED_TOLERANCE = 1.0e-6;

  private static SimWorldConfig rebuilt(final FieldOrigin origin) {
    return new SimWorldConfig(new RobotSimConfig())
        .withSeasonField("rebuilt")
        .withGamePieceCount(2)
        .withFieldOrigin(origin);
  }

  private static SimWorld headless(final FieldOrigin origin) {
    return new SimWorld(rebuilt(origin).withHeadless(true));
  }

  private static SimWorld withMujoco(final SimWorldConfig config) {
    return new SimWorld(config.withNativeRequired(true), NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  private static void assertPose(
      final Pose3d expected, final Pose3d actual, final double tolerance) {
    assertEquals(
        0.0,
        expected.getTranslation().getDistance(actual.getTranslation()),
        tolerance,
        "expected " + expected + ", but got " + actual);
    // The same rotation has two quaternions with opposite signs.
    double sameRotation =
        expected.getRotation().getQuaternion().dot(actual.getRotation().getQuaternion());
    assertEquals(1.0, Math.abs(sameRotation), tolerance, "" + actual.getRotation());
  }

  // Poses

  @Test
  void aNewWorldUsesTheOriginOfWpilib() {
    SimWorldConfig config = new SimWorldConfig(new RobotSimConfig()).withSeasonField("rebuilt");
    assertEquals(FieldOrigin.CENTER_RED, config.getFieldOrigin());
    try (SimWorld world = new SimWorld(config.withHeadless(true))) {
      // It starts 2 m from the blue wall, in the middle, and faces the red wall.
      assertPose(
          new Pose3d(MIDDLE_X - 2.0, 0.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI)),
          world.getSimPose3d(),
          TOLERANCE);
    }
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void aPoseReadsBackAsItWasSet(final FieldOrigin origin) {
    try (SimWorld world = headless(origin)) {
      for (int degrees = -170; degrees <= 180; degrees += 35) {
        Pose2d flat = new Pose2d(0.01 * degrees, -1.25, Rotation2d.fromDegrees(degrees));
        world.setSimPose(flat);
        assertPose(new Pose3d(flat), new Pose3d(world.getSimPose()), TOLERANCE);

        Pose3d raised =
            new Pose3d(2.5, 0.02 * degrees, 0.3, new Rotation3d(0.0, 0.0, Math.toRadians(degrees)));
        world.setSimPose(raised, true);
        assertPose(raised, world.getSimPose3d(), TOLERANCE);
        assertPose(raised, world.getRobot(0).getSimPose3d(), TOLERANCE);
        assertPose(raised, world.getRobotPoses(origin).getFirst(), TOLERANCE);
      }
    }
  }

  /** The same place in each frame, worked out by hand. */
  private static Pose2d samePlace(final FieldOrigin origin) {
    return switch (origin) {
      case BLUE -> new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30.0));
      case CENTER -> new Pose2d(3.0 - MIDDLE_X, 2.0 - MIDDLE_Y, Rotation2d.fromDegrees(30.0));
      case CENTER_RED -> new Pose2d(MIDDLE_X - 3.0, MIDDLE_Y - 2.0, Rotation2d.fromDegrees(-150.0));
    };
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void onePlaceHasTheRightPoseFromEveryOrigin(final FieldOrigin setFrom) {
    try (SimWorld world = headless(setFrom)) {
      world.setSimPose(samePlace(setFrom));
      for (FieldOrigin readFrom : FieldOrigin.values()) {
        assertPose(
            new Pose3d(samePlace(readFrom)), world.getRobotPoses(readFrom).getFirst(), TOLERANCE);
      }
      TelemetryPose engine = world.getSnapshot().robotPoseBlueOrigin();
      assertEquals(3.0, engine.xMeters(), TOLERANCE);
      assertEquals(2.0, engine.yMeters(), TOLERANCE);
      assertEquals(30.0, engine.toPose3d().toPose2d().getRotation().getDegrees(), TOLERANCE);
    }
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  @SuppressWarnings("deprecation") // The engine has the way back.
  void convertingToBlueAndBackChangesNothing(final FieldOrigin origin) {
    WorldSetup setup = rebuilt(origin).toWorldSetup();
    // Tilted, so that all four parts of the quaternion count.
    Pose3d pose = new Pose3d(1.5, -2.5, 0.75, new Rotation3d(0.3, -0.6, 2.0));
    try (YapsWorld engine = YapsWorld.openHeadless(setup)) {
      TelemetryPose blue = setup.fieldFrame(origin).toBlue(pose);
      assertPose(pose, engine.fromBlueOrigin(blue, origin).toPose3d(), TOLERANCE);
    }
  }

  // Velocities

  @Test
  void positiveXDrivesTowardTheBlueWallAndPositiveYFollowsTheField() {
    try (SimWorld world = headless(FieldOrigin.CENTER_RED)) {
      world.setSimPose(new Pose2d(0.0, 0.0, Rotation2d.ZERO));
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 1.0, 0.0));
      iterate(world, 50);
      Pose2d end = world.getSimPose();
      assertTrue(end.getX() > 1.0, "x = " + end.getX());
      assertTrue(end.getY() > 0.5, "y = " + end.getY());
      // From the blue corner, the robot came closer to both walls.
      TelemetryPose blue = world.getSnapshot().robotPoseBlueOrigin();
      assertEquals(MIDDLE_X - end.getX(), blue.xMeters(), TOLERANCE);
      assertEquals(MIDDLE_Y - end.getY(), blue.yMeters(), TOLERANCE);
    }
  }

  @Test
  void theSameMotionLooksTheSameFromBothOrigins() {
    try (SimWorld blue = withMujoco(rebuilt(FieldOrigin.BLUE).withRobotCount(2));
        SimWorld red = withMujoco(rebuilt(FieldOrigin.CENTER_RED).withRobotCount(2))) {
      blue.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0.5, 0.8));
      red.setFieldRelativeChassisSpeeds(new ChassisVelocities(-1.0, -0.5, 0.8));
      blue.getRobot(1).setFieldRelativeChassisSpeeds(new ChassisVelocities(0.5, -0.5, -0.4));
      red.getRobot(1).setFieldRelativeChassisSpeeds(new ChassisVelocities(-0.5, 0.5, -0.4));
      List<Pose3d> start = red.getRobotPoses(FieldOrigin.CENTER_RED);
      for (int i = 0; i < 50; i++) {
        blue.simIterate();
        red.simIterate();
        for (int robot = 0; robot < 2; robot++) {
          assertPose(
              blue.getRobot(robot).getSimPose3d(FieldOrigin.CENTER_RED),
              red.getRobot(robot).getSimPose3d(),
              SIMULATED_TOLERANCE);
        }
      }
      assertTrue(red.getRobot(0).getSimPose().getX() < start.get(0).getX() - 0.5);
      assertTrue(red.getRobot(1).getSimPose().getY() > start.get(1).getY() + 0.2);
      // Counter-clockwise is the same direction from both.
      double turned =
          red.getSimPose().getRotation().minus(start.get(0).toPose2d().getRotation()).getRadians();
      assertTrue(turned > 0.4, "turned " + turned);
    }
  }

  @Test
  void wheelsDriveTheRobotAlongItsOwnHeading() {
    Voltage volts = Volts.of(6.0);
    Rotation2d ahead = Rotation2d.ZERO;
    try (SimWorld world = headless(FieldOrigin.CENTER_RED)) {
      world.setSimPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(60.0)));
      world.getRobot(0).setModuleInputs(volts, volts, volts, volts, ahead, ahead, ahead, ahead);
      iterate(world, 50);
      Pose2d end = world.getSimPose();
      assertTrue(end.getX() > 0.2, "x = " + end.getX());
      assertEquals(60.0, Math.toDegrees(Math.atan2(end.getY(), end.getX())), 1.0);
    }
  }

  // Balls and field parts

  @Test
  void projectilesKeepTheirPlaceVelocityAndSpin() {
    ProjectileFlightState fromBlue =
        new ProjectileFlightState(
            new AerodynamicVector(6.0, 3.0, 1.0),
            new AerodynamicVector(4.0, 1.0, 5.0),
            new AerodynamicVector(2.0, -40.0, 3.0));
    ProjectileFlightState fromCenterRed =
        new ProjectileFlightState(
            new AerodynamicVector(MIDDLE_X - 6.0, MIDDLE_Y - 3.0, 1.0),
            new AerodynamicVector(-4.0, -1.0, 5.0),
            new AerodynamicVector(-2.0, 40.0, 3.0));
    try (SimWorld blue = headless(FieldOrigin.BLUE);
        SimWorld red = headless(FieldOrigin.CENTER_RED)) {
      blue.launchProjectile(fromBlue);
      red.launchProjectile(fromCenterRed);
      assertEquals(List.of(fromBlue), blue.getSnapshot().activeProjectiles());
      assertState(fromBlue, red.getSnapshot().activeProjectiles().getFirst());
      Translation3d seen =
          red.getProjectilePoses(FieldOrigin.CENTER_RED).getFirst().getTranslation();
      assertEquals(
          0.0, seen.getDistance(new Translation3d(MIDDLE_X - 6.0, MIDDLE_Y - 3.0, 1.0)), TOLERANCE);

      iterate(blue, 25);
      iterate(red, 25);
      assertState(
          blue.getSnapshot().activeProjectiles().getFirst(),
          red.getSnapshot().activeProjectiles().getFirst());
      Pose3d later = red.getProjectilePoses(FieldOrigin.CENTER_RED).getFirst();
      assertTrue(later.getX() < 2.27 - 1.0, "x = " + later.getX());
    }
  }

  private static void assertState(
      final ProjectileFlightState expected, final ProjectileFlightState actual) {
    assertVector(expected.positionMeters(), actual.positionMeters());
    assertVector(expected.velocityMetersPerSecond(), actual.velocityMetersPerSecond());
    assertVector(expected.angularVelocityRadPerSec(), actual.angularVelocityRadPerSec());
  }

  private static void assertVector(
      final AerodynamicVector expected, final AerodynamicVector actual) {
    assertEquals(expected.x(), actual.x(), TOLERANCE);
    assertEquals(expected.y(), actual.y(), TOLERANCE);
    assertEquals(expected.z(), actual.z(), TOLERANCE);
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void aPlacedGamePieceReadsBackWhereItWasPut(final FieldOrigin origin) {
    Translation3d place = new Translation3d(1.5, 2.5, 0.4);
    Translation3d other = new Translation3d(2.5, -0.5, 0.6);
    try (SimWorld world = headless(origin)) {
      SimGamePieces pieces = world.getGamePieces();
      pieces.place(0, place);
      pieces.launch(1, other, Translation3d.ZERO, Translation3d.ZERO);
      List<Pose3d> poses = pieces.getPoses(origin);
      assertEquals(0.0, poses.get(0).getTranslation().getDistance(place), TOLERANCE);
      assertEquals(0.0, poses.get(1).getTranslation().getDistance(other), TOLERANCE);
    }
  }

  @Test
  void aSpinningGamePieceFliesTheSameFromBothOrigins() {
    try (SimWorld blue = withMujoco(rebuilt(FieldOrigin.BLUE));
        SimWorld red = withMujoco(rebuilt(FieldOrigin.CENTER_RED))) {
      // Piece 0 has backspin and piece 1 flies the same shot without spin.
      Translation3d fromBlue = new Translation3d(6.5, 3.0, 1.0);
      Translation3d fromRed = new Translation3d(MIDDLE_X - 6.5, MIDDLE_Y - 3.0, 1.0);
      Translation3d shotFromBlue = new Translation3d(6.0, 0.5, 4.0);
      Translation3d shotFromRed = new Translation3d(-6.0, -0.5, 4.0);
      blue.getGamePieces().launch(0, fromBlue, shotFromBlue, new Translation3d(5.0, -60.0, 2.0));
      red.getGamePieces().launch(0, fromRed, shotFromRed, new Translation3d(-5.0, 60.0, 2.0));
      Translation3d aside = new Translation3d(0.0, 2.0, 0.0);
      assertEquals(1, blue.getGamePieces().launch(fromBlue.plus(aside), shotFromBlue));
      assertEquals(1, red.getGamePieces().launch(fromRed.minus(aside), shotFromRed));
      for (int i = 0; i < 30; i++) {
        blue.simIterate();
        red.simIterate();
        List<Pose3d> expected = blue.getGamePieces().getPoses(FieldOrigin.CENTER_RED);
        List<Pose3d> actual = red.getGamePieces().getPoses(FieldOrigin.CENTER_RED);
        for (int piece = 0; piece < 2; piece++) {
          assertPose(expected.get(piece), actual.get(piece), SIMULATED_TOLERANCE);
        }
      }
      List<Pose3d> end = red.getGamePieces().getPoses(FieldOrigin.CENTER_RED);
      assertTrue(end.get(0).getX() < 1.77 - 2.0, "x = " + end.get(0).getX());
      // Backspin lifts the ball, so a spin with the wrong sign would push it down here.
      assertTrue(end.get(0).getZ() > end.get(1).getZ() + 0.05, end.toString());
    }
  }

  /** A field pack with one loose crate. */
  private static final class CrateField implements SeasonFieldProvider {
    @Override
    public String seasonIdentifier() {
      return "crate-field";
    }

    @Override
    public SeasonFieldManifest manifest() {
      return new SeasonFieldManifest(
          "crate-field", "Crate Field", 16.54, 8.07, 1.1, 0, "none", List.of());
    }

    @Override
    public String mjcfFieldFragment() {
      return """
          <body name="crate" pos="5 3 0.15">
            <freejoint/><geom type="box" size="0.1 0.15 0.2" mass="1"/>
          </body>
          """;
    }
  }

  @Test
  void aFieldPartIsPlacedAndLaunchedInTheFrameOfTheRobotCode() {
    Pose3d fromBlue = new Pose3d(6.0, 3.0, 1.5, new Rotation3d(0.0, 0.4, 0.5));
    Pose3d fromRed = new Pose3d(2.27, 1.035, 1.5, new Rotation3d(0.0, 0.4, 0.5 - Math.PI));
    SeasonFieldProvider pack = new CrateField();
    try (SimWorld blue =
            withMujoco(rebuilt(FieldOrigin.BLUE).withGamePieceCount(0).withSeasonField(pack));
        SimWorld red =
            withMujoco(
                rebuilt(FieldOrigin.CENTER_RED).withGamePieceCount(0).withSeasonField(pack))) {
      red.getFieldParts().place("crate", fromRed);
      assertPose(fromRed, red.getFieldParts().getPose("crate", FieldOrigin.CENTER_RED), TOLERANCE);
      assertPose(fromBlue, red.getFieldParts().getPose("crate", FieldOrigin.BLUE), TOLERANCE);

      blue.getFieldParts()
          .launch(
              "crate",
              fromBlue,
              new Translation3d(2.0, 1.0, 2.0),
              new Translation3d(3.0, 1.0, 2.0));
      red.getFieldParts()
          .launch(
              "crate",
              fromRed,
              new Translation3d(-2.0, -1.0, 2.0),
              new Translation3d(-3.0, -1.0, 2.0));
      iterate(blue, 15);
      iterate(red, 15);
      Pose3d end = red.getFieldParts().getPose("crate", FieldOrigin.CENTER_RED);
      assertPose(
          blue.getFieldParts().getPose("crate", FieldOrigin.CENTER_RED), end, SIMULATED_TOLERANCE);
      assertTrue(end.getX() < 2.27 - 0.5, "x = " + end.getX());
    }
  }
}
