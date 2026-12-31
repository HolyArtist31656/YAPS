// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.AllianceColor;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.scene.RobotModel;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/** Covers a robot from its own MJCF on the 2026 field, and places where it cannot start. */
final class CustomRobotOnFieldsTest {

  /** A frame of 0.7 m by 0.7 m, 5 cm above the carpet, with a mast that can rise. */
  private static final RobotModel ROBOT =
      RobotModel.fromMjcfString(
          """
          <mujoco>
            <worldbody>
              <body name="robot">
                <freejoint/>
                <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.10" mass="45"/>
                <body name="mast" pos="0 0 0.4">
                  <joint name="j_mast" type="slide" axis="0 0 1" range="0 1"/>
                  <geom type="box" size="0.05 0.05 0.2" mass="3"/>
                </body>
              </body>
            </worldbody>
            <contact><exclude body1="robot" body2="mast"/></contact>
            <actuator><position name="mast" joint="j_mast" kp="12000" kv="600"/></actuator>
          </mujoco>
          """,
          null,
          "robot");

  private static final double HALF_LENGTH = 0.35;
  private static final double HUB_X = 4.62;
  private static final double HUB_HALF_WIDTH = 0.58;
  private static final double MIDDLE_Y = 4.035;
  private static final double BUMP_Y = 5.69;
  private static final double BLUE_TOWER_Y = 3.746;

  /** Uses the blue origin, from which field parts are measured. */
  private static SimWorldConfig config() {
    return new SimWorldConfig(
            new RobotSimConfig().withTrackWidth(Meters.of(0.58)).withRobotModel(ROBOT))
        .withFieldOrigin(FieldOrigin.BLUE)
        .withNativeRequired(true);
  }

  private static SimWorld open(final SimWorldConfig config) {
    return new SimWorld(config, NativeLibraryTestSupport.requireMujoco());
  }

  private static SimWorld openRebuilt() {
    return open(config().withSeasonField("rebuilt"));
  }

  private static Pose2d pose(final double x, final double y) {
    return new Pose2d(x, y, new Rotation2d());
  }

  private static void drive(final SimWorld world, final double speed, final int periods) {
    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(speed, 0.0, 0.0));
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  private static String refusal(final SimWorld world, final Pose2d pose) {
    return String.valueOf(
        assertThrows(RobotSimConfigurationException.class, () -> world.setSimPose(pose))
            .getMessage());
  }

  @Test
  void theHubStopsTheRobot() {
    try (SimWorld world = openRebuilt()) {
      world.setSimPose(pose(2.2, MIDDLE_Y));
      drive(world, 3.0, 100);
      assertEquals(HUB_X - HUB_HALF_WIDTH - HALF_LENGTH, world.getSimPose().getX(), 0.05);
    }
  }

  @Test
  void theWallBendsAndHoldsTheRobot() {
    try (SimWorld world = openRebuilt()) {
      world.setSimPose(pose(2.5, 7.0));
      double flex = 0.0;
      for (int i = 0; i < 100; i++) {
        drive(world, -3.0, 1);
        flex = Math.max(flex, world.getMaxPerimeterFlex().in(Meters));
      }
      assertTrue(flex > 0.005 && flex < 0.05, "flex=" + flex);
      assertEquals(HALF_LENGTH, world.getSimPose().getX(), 0.05);
    }
  }

  @Test
  void gamePiecesScoreInTheHubNextToTheRobot() {
    try (SimWorld world = open(config().withSeasonField("rebuilt").withGamePieceCount(4))) {
      world.setSimPose(pose(2.5, MIDDLE_Y));
      world
          .getGamePieces()
          .launch(new Translation3d(HUB_X, MIDDLE_Y, 2.1), new Translation3d(0.0, 0.0, -0.5));
      int blue = 0;
      for (int i = 0; i < 100; i++) {
        drive(world, 0.0, 1);
        for (ScoredGamePiece scored : world.getGamePieces().pollScored()) {
          assertEquals(AllianceColor.BLUE, scored.alliance());
          blue++;
        }
      }
      assertEquals(1, blue);
    }
  }

  @Test
  void theRobotCrossesABump() {
    try (SimWorld world = openRebuilt()) {
      world.setSimPose(pose(3.0, BUMP_Y));
      double highest = 0.0;
      double steepest = 0.0;
      for (int i = 0; i < 100; i++) {
        drive(world, 2.0, 1);
        Pose3d robot = world.getSimPose3d();
        highest = Math.max(highest, robot.getZ());
        steepest = Math.max(steepest, Math.abs(robot.getRotation().getY()));
      }
      assertTrue(world.getSimPose().getX() > 5.8, "x=" + world.getSimPose().getX());
      assertTrue(highest > 0.08 && highest < 0.3, "highest=" + highest);
      assertTrue(Math.toDegrees(steepest) > 8.0, "tilt=" + Math.toDegrees(steepest));
      assertEquals(0.0, world.getSimPose3d().getZ(), 0.01);
    }
  }

  @Test
  void aStartInsideTheFieldIsRefusedWithTheNameOfThePart() {
    try (SimWorld world = openRebuilt()) {
      Pose2d start = world.getSimPose();
      for (double x : new double[] {4.0, 4.35, 4.62, 5.2}) {
        String message = refusal(world, pose(x, BUMP_Y));
        assertTrue(message.startsWith("SimWorld.setSimPose(...): "), message);
        assertTrue(message.contains("the ramp 'blue_north_bump'"), message);
        assertTrue(message.contains(String.format(Locale.ROOT, "x = %.2f m", x)), message);
      }
      assertTrue(refusal(world, pose(HUB_X, MIDDLE_Y)).contains("'blue_hub_funnel_"));
      assertTrue(refusal(world, pose(0.2, 7.0)).contains("'wall_blue_flex'"));
      assertTrue(
          refusal(world, pose(1.3, BLUE_TOWER_Y)).contains("the obstacle 'blue_alliance_tower'"));
      assertEquals(start, world.getSimPose());

      // High enough above the Bump, the robot is free and drops onto it.
      world.setSimPose(new Pose3d(HUB_X, BUMP_Y, 0.2, new Rotation3d()), true);
      double highest = 0.0;
      for (int i = 0; i < 100; i++) {
        drive(world, 0.0, 1);
        highest = Math.max(highest, world.getSimPose3d().getZ());
      }
      assertTrue(highest < 0.25, "highest=" + highest);
    }
  }

  @Test
  void aRobotMayStartWithItsBumpersOnAWallOrTheHub() {
    try (SimWorld world = openRebuilt()) {
      for (Pose2d touching :
          new Pose2d[] {
            pose(HALF_LENGTH, 7.0), pose(HUB_X - HUB_HALF_WIDTH - HALF_LENGTH, MIDDLE_Y)
          }) {
        world.stop();
        world.setSimPose(touching);
        drive(world, 0.0, 50);
        assertEquals(touching.getX(), world.getSimPose().getX(), 0.02);
        assertEquals(0.0, world.getSimPose3d().getZ(), 0.005);
      }
    }
  }

  /** Robot code may reset its pose at any time, also in the middle of an impact. */
  @Test
  void aResetInPlaceWhileTheRobotPushesIsAllowed() {
    double[][] startAndSpeed = {{2.5, 7.0, -4.5}, {2.2, MIDDLE_Y, 4.5}};
    for (double[] run : startAndSpeed) {
      try (SimWorld world = openRebuilt()) {
        world.setSimPose(pose(run[0], run[1]));
        for (int i = 0; i < 100; i++) {
          drive(world, run[2], 1);
          world.setSimPose(world.getSimPose());
        }
        double x = world.getSimPose().getX();
        drive(world, run[2], 1);
        assertEquals(x, world.getSimPose().getX(), 0.005);
        assertEquals(0.0, world.getSimPose3d().getZ(), 0.005);
      }
    }
  }

  /** The second robot is never asked to move, so any trace of the refused calls would show. */
  @Test
  void aRefusedMoveChangesNothing() {
    try (SimWorld asked = openRebuilt();
        SimWorld untouched = openRebuilt()) {
      for (SimWorld world : new SimWorld[] {asked, untouched}) {
        world.setSimPose(pose(6.5, 2.5));
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.5, 1.0));
      }
      for (int i = 0; i < 50; i++) {
        asked.simIterate();
        untouched.simIterate();
        Pose3d before = asked.getSimPose3d();
        refusal(asked, pose(HUB_X, MIDDLE_Y));
        assertThrows(
            RobotSimConfigurationException.class,
            () -> asked.setSimPose(new Pose3d(HUB_X, BUMP_Y, 0.0, new Rotation3d()), true));
        assertEquals(before, asked.getSimPose3d());
        assertEquals(untouched.getSimPose3d(), asked.getSimPose3d());
      }
      assertTrue(asked.getSimPose().getX() > 7.5, "x=" + asked.getSimPose().getX());
    }
  }

  @Test
  void aGamePieceInTheWayIsNoReasonToRefuse() {
    try (SimWorld world = open(config().withSeasonField("rebuilt").withGamePieceCount(1))) {
      world.getGamePieces().place(0, new Translation3d(7.0, MIDDLE_Y, 0.075));
      world.setSimPose(pose(7.0, MIDDLE_Y));
      assertEquals(7.0, world.getSimPose().getX(), 1.0e-9);
    }
  }

  /** The origin is a common value for a pose that is not known yet. */
  @Test
  void theOriginIsFreeInTheMiddleOfTheFieldButNotInTheBlueCorner() {
    try (SimWorld world = openRebuilt()) {
      assertTrue(refusal(world, new Pose2d()).contains("'wall_"));
    }
    try (SimWorld world =
        open(config().withSeasonField("rebuilt").withFieldOrigin(FieldOrigin.CENTER_RED))) {
      world.setSimPose(new Pose2d());
      drive(world, 0.0, 10);
      assertEquals(0.0, world.getSimPose().getX(), 0.01);
    }
  }

  @Test
  void theMechanismsCountWhereTheyAre() {
    FieldObstacle beam = new FieldObstacle("beam", 8.0, 4.0, 1.2, 0.1, 1.0, 0.1);
    try (SimWorld world = open(config().withObstacles(beam))) {
      Pose2d below = pose(8.0, 4.0);
      world.setSimPose(below);
      world.setSimPose(pose(5.0, 4.0));
      world.getRobot(0).setMotorCommand("mast", 0.7);
      drive(world, 0.0, 100);
      assertTrue(refusal(world, below).contains("the obstacle 'beam'"));
    }
  }

  /** The world chooses the first place, so there has to be time to move the robot away. */
  @Test
  void anOccupiedFirstPlaceIsAnErrorOnlyIfTheRobotStaysThere() {
    SimWorldConfig blocked =
        config().withObstacles(FieldObstacle.standingOnCarpet("cart", 2.0, 4.0, 0.3, 0.5, 1.0));
    try (SimWorld world = open(blocked)) {
      String message =
          String.valueOf(
              assertThrows(RobotSimConfigurationException.class, world::simIterate).getMessage());
      assertTrue(message.startsWith("RobotSimConfig.withRobotModel(RobotModel): "), message);
      assertTrue(message.contains("the obstacle 'cart'"), message);
      world.setSimPose(pose(5.0, 4.0));
      drive(world, 0.0, 10);
      assertEquals(5.0, world.getSimPose().getX(), 0.01);
    }
  }
}
