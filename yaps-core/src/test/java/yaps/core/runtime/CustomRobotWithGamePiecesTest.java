// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.FieldOrigin;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.RobotModel;
import yaps.fieldpack.rebuilt.RebuiltField;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/** Covers a robot from its own MJCF among game pieces, and the worlds it cannot be in. */
@SuppressWarnings("deprecation") // One test opens the engine behind SimWorld.
final class CustomRobotWithGamePiecesTest {

  /** A chassis with a lift whose tray, 0.5 m by 0.5 m, has a rim that keeps a ball in. */
  private static final RobotModel TRAY_ROBOT =
      RobotModel.fromMjcfString(
          """
          <mujoco>
            <worldbody>
              <body name="robot">
                <freejoint/>
                <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.12" mass="45"/>
                <body name="tray" pos="0 0 0.3">
                  <joint name="j_tray" type="slide" axis="0 0 1" range="0 1"/>
                  <geom type="box" size="0.25 0.25 0.02" mass="3"/>
                  <geom type="box" size="0.25 0.01 0.1" pos="0 0.25 0.1" mass="0.5"/>
                  <geom type="box" size="0.25 0.01 0.1" pos="0 -0.25 0.1" mass="0.5"/>
                  <geom type="box" size="0.01 0.25 0.1" pos="0.25 0 0.1" mass="0.5"/>
                  <geom type="box" size="0.01 0.25 0.1" pos="-0.25 0 0.1" mass="0.5"/>
                </body>
              </body>
            </worldbody>
            <contact><exclude body1="robot" body2="tray"/></contact>
            <actuator><position name="tray" joint="j_tray" kp="12000" kv="600"/></actuator>
          </mujoco>
          """,
          null,
          "robot");

  private static final double BALL_RADIUS = ArenaTestScenes.RADIUS;

  /** Uses the blue origin, from which obstacles are measured. */
  private static SimWorldConfig config() {
    return new SimWorldConfig(new RobotSimConfig().withRobotModel(TRAY_ROBOT))
        .withFieldOrigin(FieldOrigin.BLUE)
        .withNativeRequired(true);
  }

  private static SimWorld open(final SimWorldConfig config) {
    return new SimWorld(config, NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  private static Translation3d piece(final SimWorld world, final int activeIndex) {
    return world.getGamePieces().getPoses(FieldOrigin.BLUE).get(activeIndex).getTranslation();
  }

  @Test
  void theRobotPushesAGamePieceAndLeavesTheOthersAlone() {
    try (SimWorld world = open(config().withGamePieceCount(3))) {
      world.setSimPose(new Pose2d(3.0, 4.0, new Rotation2d()));
      Translation3d ahead = new Translation3d(4.2, 4.0, BALL_RADIUS);
      Translation3d aside = new Translation3d(4.2, 6.5, BALL_RADIUS);
      world.getGamePieces().place(0, aside);
      world.getGamePieces().place(1, ahead);
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      iterate(world, 75);

      double front = world.getSimPose().getX() + 0.35;
      assertTrue(front > ahead.getX(), "front at " + front);
      Translation3d pushed = piece(world, 1);
      assertTrue(pushed.getX() > front, "ball at " + pushed + ", robot front at " + front);
      assertEquals(0.0, piece(world, 0).getDistance(aside), 0.01);
      assertEquals(2, world.getGamePieces().getPoses(FieldOrigin.BLUE).size());
      assertEquals(0, world.getFieldPanelPoses(FieldOrigin.BLUE).size());
    }
  }

  @Test
  void aMechanismLiftsAGamePiece() {
    try (SimWorld world = open(config().withGamePieceCount(2))) {
      SimRobot robot = world.getRobot(0);
      Translation3d tray = world.getSimPose3d().getTranslation().plus(new Translation3d(0, 0, 0.3));
      world.getGamePieces().place(1, tray.plus(new Translation3d(0.0, 0.0, 0.02 + BALL_RADIUS)));
      // Raised at 0.35 m/s. A sudden command would throw the ball out of the tray.
      for (int i = 1; i <= 100; i++) {
        robot.setMotorCommand("tray", 0.007 * i);
        world.simIterate();
      }
      iterate(world, 50);
      double lift = robot.getJointPosition("j_tray");
      assertEquals(0.7, lift, 0.02);
      assertEquals(0.3 + lift + 0.02 + BALL_RADIUS, piece(world, 0).getZ(), 0.02);

      List<Pose3d> components = robot.getComponentPoses();
      assertEquals(List.of("tray"), robot.getComponentBodyNames());
      assertEquals(0.3 + lift, components.getFirst().getZ(), 1.0e-6);
    }
  }

  /**
   * Parked pieces must not change the robot. This also catches a wrong timestep, which would let
   * the mechanism and the chassis run at half or double speed.
   */
  @Test
  void parkedGamePiecesDoNotChangeHowTheRobotMoves() {
    SimWorldConfig full =
        new SimWorldConfig(
                new RobotSimConfig()
                    .withRobotModel(TRAY_ROBOT)
                    .withGamePieceVariation(GamePieceVariationSpec.foamBallProductionAndAging()))
            .withFieldOrigin(FieldOrigin.BLUE)
            .withNativeRequired(true)
            .withGamePieceCount(120);
    try (SimWorld alone = open(config());
        SimWorld crowded = open(full)) {
      for (SimWorld world : List.of(alone, crowded)) {
        world.getRobot(0).setMotorCommand("tray", 0.5);
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.5, 1.0));
      }
      for (int i = 0; i < 50; i++) {
        alone.simIterate();
        crowded.simIterate();
        Pose3d expected = alone.getSimPose3d();
        Pose3d actual = crowded.getSimPose3d();
        assertEquals(
            0.0, expected.getTranslation().getDistance(actual.getTranslation()), 1.0e-4, "at " + i);
        assertEquals(
            alone.getRobot(0).getJointPosition("j_tray"),
            crowded.getRobot(0).getJointPosition("j_tray"),
            1.0e-4);
      }
      assertTrue(alone.getSimPose().getX() > 3.0);
    }
  }

  @Test
  void theSameRunGivesTheSameResult() {
    try (SimWorld first = open(config().withGamePieceCount(10));
        SimWorld second = open(config().withGamePieceCount(10))) {
      for (SimWorld world : List.of(first, second)) {
        for (int i = 0; i < 10; i++) {
          world
              .getGamePieces()
              .launch(new Translation3d(3.5 + 0.3 * i, 4.0, 0.5), new Translation3d(-2.0, 0, 1));
        }
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
        world.getRobot(0).setMotorCommand("tray", 0.4);
      }
      for (int i = 0; i < 100; i++) {
        first.simIterate();
        second.simIterate();
        assertEquals(first.getSnapshot(), second.getSnapshot());
        assertEquals(
            first.getGamePieces().getPoses(FieldOrigin.BLUE),
            second.getGamePieces().getPoses(FieldOrigin.BLUE));
      }
    }
  }

  @Test
  void obstaclesStopTheRobotNextToGamePieces() {
    try (SimWorld world =
        open(
            config()
                .withGamePieceCount(1)
                .withObstacles(FieldObstacle.standingOnCarpet("cart", 5.0, 4.0, 0.3, 0.5, 1.0)))) {
      world.setSimPose(new Pose3d(3.0, 4.0, 0.0, new Rotation3d()), true);
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      iterate(world, 150);
      assertEquals(5.0 - 0.3 - 0.35, world.getSimPose().getX(), 0.05);
    }
  }

  private static void assertRefused(
      final SimWorldConfig config, final String option, final String reason) {
    // The missing library must not matter, so that the message names the real mistake.
    for (Path library : new Path[] {null, Path.of("missing")}) {
      String message =
          String.valueOf(
              assertThrows(
                      RobotSimConfigurationException.class, () -> new SimWorld(config, library))
                  .getMessage());
      assertTrue(message.startsWith("RobotSimConfig.withRobotModel(RobotModel): "), message);
      assertTrue(message.contains(option), message);
      assertTrue(message.contains(reason), message);
    }
  }

  @Test
  void worldsThatACustomRobotCannotBeInAreRefusedWithTheReason() {
    assertRefused(
        config().withRobotCount(2).withGamePieceCount(5), "withRobotCount(2)", "the only robot");
    assertRefused(
        config().withNativeRequired(false).withHeadless(true),
        "withHeadless(true)",
        "MuJoCo has to simulate");
    assertRefused(config().withSeasonField("rebuilt"), "withSeasonField(\"rebuilt\")", "ramps");
    assertRefused(config().withField(RebuiltField.createConfig()), "withField(...)", "flat carpet");
  }

  /** The engine checks this too, because SimWorld is not its only caller. */
  @Test
  void theEngineRefusesSeveralRobotsBeforeItOpensTheLibrary() {
    WorldSetup setup = config().withRobotCount(3).toWorldSetup();
    String message =
        String.valueOf(
            assertThrows(
                    RobotSimConfigurationException.class,
                    () -> YapsWorld.openWithRobotModel(Path.of("missing"), setup, TRAY_ROBOT))
                .getMessage());
    assertTrue(message.contains("only robot") && message.contains("3"), message);
  }
}
