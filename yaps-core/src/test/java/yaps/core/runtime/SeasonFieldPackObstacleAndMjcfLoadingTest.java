// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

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
import yaps.core.config.RobotSimulationConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.RobotModel;
import yaps.fieldpack.rebuilt.RebuiltField;
import yaps.fieldpack.rebuilt.RebuiltSeasonFieldProvider;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldManifest.FieldObstacle;
import yaps.spi.SeasonFieldProvider;

/** Proves that everything in a season field pack becomes solid in MuJoCo. */
final class SeasonFieldPackObstacleAndMjcfLoadingTest {

  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;
  private static final double WALL_FACE_X = 5.0;

  /** Half the length of the built-in robot on a field without ramps. */
  private static final double ROBOT_HALF_LENGTH = 0.35;

  private static final FieldObstacle WALL =
      FieldObstacle.standingOnCarpet("center_wall", WALL_FACE_X + 0.1, 4.0, 0.1, 2.0, 1.0);

  private static final String SHELF =
      "<geom name=\"shelf\" type=\"box\" pos=\"8 4 1.0\" size=\"0.5 0.5 0.05\"/>";

  /** A field pack as a team would write it. */
  private record TeamFieldPack(List<FieldObstacle> obstacles, String mjcfFieldFragment)
      implements SeasonFieldProvider {

    @Override
    public String seasonIdentifier() {
      return "team-field";
    }

    @Override
    public SeasonFieldManifest manifest() {
      return new SeasonFieldManifest(
          "team-field", "Team Field", FIELD_LENGTH, FIELD_WIDTH, 1.1, 0, "none", obstacles);
    }
  }

  /** Field packs are measured from the blue origin, so these tests are too. */
  private static SimWorldConfig config() {
    return new SimWorldConfig(new RobotSimConfig()).withFieldOrigin(FieldOrigin.BLUE);
  }

  private static SimWorldConfig packConfig(final List<FieldObstacle> obstacles, final String mjcf) {
    return config().withSeasonField(new TeamFieldPack(obstacles, mjcf));
  }

  private static SimWorld open(final SimWorldConfig config) {
    return new SimWorld(config.withNativeRequired(true), NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  /** Drives toward the red alliance wall for three seconds and returns the last X. */
  private static double driveForward(final SimWorld world) {
    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(3.0, 0.0, 0.0));
    iterate(world, 150);
    return world.getSimPose().getX();
  }

  private static double ballHeight(final SimWorld world) {
    return world.getGamePieces().getPoses(FieldOrigin.BLUE).getFirst().getZ();
  }

  // Obstacles in the manifest

  @Test
  void obstacleInTheManifestStopsTheRobot() {
    try (SimWorld openField = open(packConfig(List.of(), ""));
        SimWorld withWall = open(packConfig(List.of(WALL), ""))) {
      assertTrue(driveForward(openField) > WALL_FACE_X + 2.0, "nothing in the way");
      double stoppedAt = driveForward(withWall);
      assertEquals(WALL_FACE_X - ROBOT_HALF_LENGTH, stoppedAt, 0.05);
    }
  }

  @Test
  void obstaclesOfTheConfigAddToThoseOfThePack() {
    FieldObstacle nearer =
        FieldObstacle.standingOnCarpet("near_wall", WALL_FACE_X - 0.9, 4.0, 0.1, 2.0, 1.0);
    SimWorldConfig both = packConfig(List.of(WALL), "").withObstacles(nearer);
    assertEquals(List.of(nearer), both.getFieldObstacles());
    try (SimWorld world = open(both)) {
      assertEquals(WALL_FACE_X - 1.0 - ROBOT_HALF_LENGTH, driveForward(world), 0.05);
      // On the far side of the first wall, the one of the pack is still there.
      world.stop();
      world.setSimPose(new Pose2d(7.0, 4.0, new Rotation2d()));
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-3.0, 0.0, 0.0));
      iterate(world, 150);
      assertEquals(WALL_FACE_X + 0.2 + ROBOT_HALF_LENGTH, world.getSimPose().getX(), 0.05);
    }
  }

  @Test
  void obstacleOfThePackStopsACustomRobot() {
    RobotModel box =
        RobotModel.fromMjcfString(
            """
            <mujoco>
              <worldbody>
                <body name="robot">
                  <freejoint/>
                  <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.15" mass="45"/>
                </body>
              </worldbody>
            </mujoco>
            """,
            null,
            "robot");
    SeasonFieldProvider pack = new TeamFieldPack(List.of(WALL), "");
    SimWorldConfig custom =
        new SimWorldConfig(new RobotSimConfig().withRobotModel(box))
            .withSeasonField(pack)
            .withFieldOrigin(FieldOrigin.BLUE);
    try (SimWorld world = open(custom)) {
      assertEquals(WALL_FACE_X - 0.35, driveForward(world), 0.05);
    }
    String message =
        String.valueOf(
            assertThrows(
                    RobotSimConfigurationException.class,
                    () -> open(custom.withSeasonField("rebuilt")))
                .getMessage());
    assertTrue(message.contains("withSeasonField(\"rebuilt\")"), message);
  }

  // Walls and moving parts

  @Test
  void packWithoutSolidWallsLetsTheRobotLeaveTheField() {
    SeasonFieldProvider walled = new TeamFieldPack(List.of(), "");
    SeasonFieldProvider open =
        new SeasonFieldProvider() {
          @Override
          public String seasonIdentifier() {
            return walled.seasonIdentifier();
          }

          @Override
          public SeasonFieldManifest manifest() {
            return walled.manifest();
          }

          @Override
          public String mjcfFieldFragment() {
            return "";
          }

          @Override
          public boolean hasSolidWalls() {
            return false;
          }
        };
    double wall = FIELD_LENGTH - ROBOT_HALF_LENGTH;
    for (SeasonFieldProvider pack : List.of(walled, open)) {
      try (SimWorld world = open(config().withSeasonField(pack))) {
        world.setSimPose(new Pose2d(wall - 1.0, 4.0, new Rotation2d()));
        double end = driveForward(world);
        assertEquals(pack.hasSolidWalls(), end < wall + 0.05, "stopped at " + end);
      }
    }
  }

  @Test
  void customRobotPushesALoosePartOfThePack() {
    String parts =
        """
        <body name="crate" pos="5 4 0.15">
          <freejoint/><geom type="box" size="0.15 0.15 0.15" mass="1"/>
        </body>
        <body name="door" pos="8 1 1">
          <joint type="hinge" axis="0 0 1"/><geom type="box" size="0.02 0.4 0.4" mass="1"/>
        </body>
        """;
    RobotModel box =
        RobotModel.fromMjcfString(
            """
            <mujoco><worldbody><body name="robot"><freejoint/>
              <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.15" mass="45"/>
              <body name="lift"><joint type="slide"/><geom size="0.05" mass="1"/></body>
            </body></worldbody></mujoco>
            """,
            null,
            "robot");
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig().withRobotModel(box))
            .withSeasonField(new TeamFieldPack(List.of(), parts))
            .withFieldOrigin(FieldOrigin.BLUE);
    try (SimWorld world = open(config)) {
      SimFieldParts field = world.getFieldParts();
      assertEquals(List.of("crate", "door"), field.getNames());
      assertEquals(5.0, field.getPose("crate", FieldOrigin.BLUE).getX(), 1.0e-9);
      double robotX = driveForward(world);
      double crateX = field.getPose("crate", FieldOrigin.BLUE).getX();
      assertTrue(crateX > robotX + 0.45, "robot " + robotX + ", crate " + crateX);

      Pose3d start = new Pose3d(3.0, 6.0, 1.0, new Rotation3d(0.0, 0.0, 1.0));
      field.launch("crate", start, new Translation3d(2.0, 0.0, 2.0), Translation3d.ZERO);
      assertEquals(start, field.getPose("crate", FieldOrigin.BLUE));
      iterate(world, 10);
      assertEquals(3.4, field.getPose("crate", FieldOrigin.BLUE).getX(), 0.02);
      field.place("crate", start);
      assertEquals(3.0, field.getPose("crate", FieldOrigin.BLUE).getX(), 1.0e-9);

      String message =
          String.valueOf(
              assertThrows(IllegalArgumentException.class, () -> field.place("door", start))
                  .getMessage());
      assertTrue(message.contains("<freejoint/>"), message);
      Pose3d broken = new Pose3d(Double.NaN, 6.0, 1.0, Rotation3d.ZERO);
      message =
          String.valueOf(
              assertThrows(IllegalArgumentException.class, () -> field.place("crate", broken))
                  .getMessage());
      assertTrue(message.contains("finite"), message);
      assertThrows(IllegalArgumentException.class, () -> field.place("crat", start));
      assertThrows(IllegalArgumentException.class, () -> field.getPose("wall", FieldOrigin.BLUE));
    }
    try (SimWorld world = open(packConfig(List.of(), ""))) {
      assertEquals(List.of(), world.getFieldParts().getNames());
    }
  }

  @Test
  void partsOfThePackAreReadableBeforeTheFirstStepAndNotAfterClosing() {
    String crate =
        """
        <body name="crate" pos="5 4 0.15">
          <freejoint/><geom type="box" size="0.15 0.15 0.15" mass="1"/>
        </body>
        """;
    SimWorld world = open(packConfig(List.of(), crate).withGamePieceCount(2));
    SimFieldParts field = world.getFieldParts();
    Pose3d start = field.getPose("crate", FieldOrigin.BLUE);
    assertEquals(new Translation3d(5.0, 4.0, 0.15), start.getTranslation());
    world.close();
    assertThrows(IllegalStateException.class, () -> field.getPose("crate", FieldOrigin.BLUE));
    assertThrows(IllegalStateException.class, () -> field.place("crate", start));
  }

  @Test
  void centerRedTurnsAPartOfThePackAroundTheMiddleOfTheField() {
    String crate =
        """
        <body name="crate" pos="5 3 0.15">
          <freejoint/><geom type="box" size="0.15 0.15 0.15" mass="1"/>
        </body>
        """;
    try (SimWorld world = open(packConfig(List.of(), crate))) {
      Pose3d pose = world.getFieldParts().getPose("crate", FieldOrigin.CENTER_RED);
      assertEquals(0.5 * FIELD_LENGTH - 5.0, pose.getX(), 1.0e-9);
      assertEquals(0.5 * FIELD_WIDTH - 3.0, pose.getY(), 1.0e-9);
      assertEquals(0.15, pose.getZ(), 1.0e-9);
      assertEquals(Math.PI, Math.abs(pose.getRotation().getZ()), 1.0e-9);
    }
  }

  // Elements in the MJCF fragment

  @Test
  void geomInTheFragmentCatchesADroppedGamePiece() {
    try (SimWorld openField = open(packConfig(List.of(), "").withGamePieceCount(1));
        SimWorld withShelf = open(packConfig(List.of(), SHELF).withGamePieceCount(1))) {
      double radius = config().getGamePieceRadius().in(Meters);
      for (SimWorld world : List.of(openField, withShelf)) {
        world.getGamePieces().place(0, new Translation3d(8.0, 4.0, 1.6));
        iterate(world, 300);
      }
      assertEquals(radius, ballHeight(openField), 0.02);
      assertEquals(1.05 + radius, ballHeight(withShelf), 0.02);
    }
  }

  @Test
  void geomInTheFragmentStopsALaunchedGamePieceAndTheRobot() {
    String wall = "<geom type=\"box\" pos=\"5.1 4 1\" size=\"0.1 2 1\"/>";
    try (SimWorld world = open(packConfig(List.of(), wall).withGamePieceCount(1))) {
      world
          .getGamePieces()
          .launch(new Translation3d(3.5, 5.0, 1.0), new Translation3d(10.0, 0.0, 1.0));
      double farthest = 0.0;
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(3.0, 0.0, 0.0));
      for (int i = 0; i < 150; i++) {
        world.simIterate();
        farthest =
            Math.max(farthest, world.getGamePieces().getPoses(FieldOrigin.BLUE).getFirst().getX());
      }
      assertTrue(farthest > 4.5 && farthest < WALL_FACE_X, "farthest=" + farthest);
      assertEquals(WALL_FACE_X - ROBOT_HALF_LENGTH, world.getSimPose().getX(), 0.05);
    }
  }

  @Test
  void bodiesInTheFragmentAreNotReportedAsBendingPanels() {
    String door =
        """
        <body name="door" pos="8 4 1">
          <joint type="hinge" axis="0 0 1" stiffness="1" damping="0.1"/>
          <geom type="box" size="0.02 0.4 0.4" mass="1"/>
        </body>
        """;
    try (SimWorld world = open(packConfig(List.of(), door).withGamePieceCount(1))) {
      iterate(world, 5);
      assertEquals(List.of(), world.getFieldPanelPoses(FieldOrigin.BLUE));
      assertEquals(0.0, world.getMaxPerimeterFlex().in(Meters));
    }
  }

  @Test
  void brokenFragmentNamesTheFieldPack() {
    // Outside assertThrows, which would report a skipped test as the wrong exception.
    Path library = NativeLibraryTestSupport.requireMujoco();
    SimWorldConfig broken = packConfig(List.of(), "<not_an_element/>").withNativeRequired(true);
    String message =
        String.valueOf(
            assertThrows(IllegalStateException.class, () -> new SimWorld(broken, library))
                .getMessage());
    assertTrue(message.contains("team-field"), message);
    assertTrue(message.contains("mjcfFieldFragment()"), message);
    assertTrue(message.contains("not_an_element"), message);
  }

  // The 2026 field

  @Test
  void rebuiltIsFoundByNameAndScoresForTheRightAlliance() {
    SimWorldConfig rebuilt = config().withSeasonField("rebuilt").withGamePieceCount(2);
    assertInstanceOf(RebuiltSeasonFieldProvider.class, rebuilt.getSeasonField());
    ArenaFieldConfig field = rebuilt.getFieldConfig().orElseThrow();
    assertEquals(16.54, field.fieldLengthMeters());
    assertEquals(8.07, field.fieldWidthMeters());
    assertEquals(4, field.ramps().size());
    assertEquals(2, field.funnels().size());
    assertEquals(2, field.backstopNets().size());
    assertEquals(0.075, rebuilt.getGamePieceRadius().in(Meters));
    assertEquals(0.2155, rebuilt.getGamePieceMass().in(Kilograms));

    try (SimWorld world = open(rebuilt)) {
      SeasonFieldManifest manifest = world.getFieldManifest();
      assertEquals(8.07, manifest.fieldWidthMeters());
      assertEquals(
          List.of("blue_alliance_tower", "red_alliance_tower"),
          manifest.obstacles().stream().map(FieldObstacle::name).toList());
      // 4 walls, 2 funnels of 6 panels and 2 nets.
      world.simIterate();
      assertEquals(18, world.getFieldPanelPoses(FieldOrigin.BLUE).size());

      double middle = 0.5 * 8.07;
      world.getGamePieces().place(0, new Translation3d(4.62, middle, 2.0));
      assertEquals(List.of(new ScoredGamePiece(0, AllianceColor.BLUE)), waitForScore(world));
      world.getGamePieces().place(1, new Translation3d(16.54 - 4.62, middle, 2.0));
      assertEquals(List.of(new ScoredGamePiece(1, AllianceColor.RED)), waitForScore(world));
    }
  }

  @Test
  void centerOfThe2026FieldIsInTheMiddleOfItsWalls() {
    for (SimWorldConfig rebuilt :
        List.of(
            config().withSeasonField("rebuilt"),
            // The walls of the 2026 field on the wider default field.
            config().withField(RebuiltField.createConfig()))) {
      try (SimWorld world = open(rebuilt)) {
        world.setSimPose(new Pose2d(0.5 * 16.54, 0.5 * 8.07, Rotation2d.ZERO));
        for (FieldOrigin origin : List.of(FieldOrigin.CENTER, FieldOrigin.CENTER_RED)) {
          Pose3d middle = world.getRobotPoses(origin).getFirst();
          assertEquals(0.0, middle.getX(), 1.0e-9, origin.toString());
          assertEquals(0.0, middle.getY(), 1.0e-9, origin.toString());
        }
      }
    }
  }

  private static List<ScoredGamePiece> waitForScore(final SimWorld world) {
    for (int i = 0; i < 100; i++) {
      world.simIterate();
      List<ScoredGamePiece> scored = world.getGamePieces().pollScored();
      if (!scored.isEmpty()) {
        return scored;
      }
    }
    return List.of();
  }

  @Test
  void rebuiltTowerStopsTheRobotAndTheBumpLiftsIt() {
    try (SimWorld world = open(config().withSeasonField("rebuilt"))) {
      double towerFace = 1.175 + 0.275;
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-2.0, 0.0, 0.0));
      iterate(world, 100);
      double stoppedAt = world.getSimPose().getX();
      assertTrue(stoppedAt > towerFace + 0.35 && stoppedAt < 2.0, "stoppedAt=" + stoppedAt);

      world.stop();
      world.setSimPose(new Pose2d(3.0, 2.38, new Rotation2d()));
      iterate(world, 10);
      double flat = world.getSimPose3d().getZ();
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      double highest = flat;
      for (int i = 0; i < 100; i++) {
        world.simIterate();
        highest = Math.max(highest, world.getSimPose3d().getZ());
      }
      assertTrue(highest > flat + 0.05, "highest=" + highest + " flat=" + flat);
    }
  }

  @Test
  void rebuiltBumpsAreHdpePlastic() {
    var ramps = RebuiltField.createConfig().ramps();
    assertEquals(4, ramps.size());
    for (var ramp : ramps) {
      assertEquals(FieldMaterialPreset.HDPE, ramp.material(), ramp.name());
    }
  }

  @Test
  @SuppressWarnings("deprecation") // Compares with the older field format.
  void rebuiltFieldEqualsTheOlderFieldSpec() {
    assertEquals(
        RebuiltField.createConfig(),
        ArenaFieldSpec.rebuilt2026Default(16.54, 8.07).toFieldConfig(16.54, 8.07));
  }

  @Test
  @SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
  void olderConfigLoadsAFieldPackByNameToo() {
    RobotSimulationConfig robot =
        RobotSimulationConfig.builder().withSeasonField("rebuilt").build();
    try (YapsWorld world = YapsWorld.create(robot, NativeLibraryTestSupport.requireMujoco())) {
      assertEquals(8.07, world.fieldManifest().fieldWidthMeters());
      world.setHolonomicDriveTarget(-2.0, 0.0, 0.0);
      for (int i = 0; i < 100; i++) {
        world.stepRobotPeriod();
      }
      double stoppedAt = world.robotPoseBlueOrigin(0).xMeters();
      assertTrue(stoppedAt > 1.45 + 0.35 && stoppedAt < 2.0, "stoppedAt=" + stoppedAt);
    }
  }

  // Selecting a field

  @Test
  void unknownFieldNameListsTheInstalledOnes() {
    String message =
        String.valueOf(
            assertThrows(
                    RobotSimConfigurationException.class, () -> config().withSeasonField("rebuild"))
                .getMessage());
    assertTrue(message.contains("SimWorldConfig.withSeasonField(String)"), message);
    assertTrue(message.contains("'rebuild'"), message);
    assertTrue(message.contains("rebuilt"), message);
    assertTrue(message.contains(StandardArenaFieldProvider.SEASON_ID), message);
  }

  @Test
  void ownSettingsWinOverTheFieldPackInAnyOrder() {
    ArenaFieldConfig flat =
        new ArenaFieldConfig(16.54, 8.07, null, List.of(), List.of(), List.of());
    SimWorldConfig before =
        config()
            .withGamePieceRadius(Meters.of(0.1))
            .withGamePieceMass(Kilograms.of(0.3))
            .withField(flat)
            .withSeasonField("rebuilt");
    SimWorldConfig after =
        config()
            .withSeasonField("rebuilt")
            .withField(flat)
            .withGamePieceMass(Kilograms.of(0.3))
            .withGamePieceRadius(Meters.of(0.1));
    for (SimWorldConfig config : List.of(before, after)) {
      assertEquals(0.1, config.getGamePieceRadius().in(Meters));
      assertEquals(0.3, config.getGamePieceMass().in(Kilograms));
      assertEquals(flat, config.getFieldConfig().orElseThrow());
    }
  }

  @Test
  void defaultFieldStaysOpenCarpet() {
    SimWorldConfig standard = config();
    assertInstanceOf(StandardArenaFieldProvider.class, standard.getSeasonField());
    FieldObstacle pillar = standard.getSeasonField().manifest().obstacles().getFirst();
    try (SimWorld world = open(standard)) {
      world.setSimPose(
          new Pose2d(pillar.centerXMeters() - 2.0, pillar.centerYMeters(), new Rotation2d()));
      assertTrue(driveForward(world) > pillar.centerXMeters() + 1.0, "pillar is not loaded");
    }
  }
}
