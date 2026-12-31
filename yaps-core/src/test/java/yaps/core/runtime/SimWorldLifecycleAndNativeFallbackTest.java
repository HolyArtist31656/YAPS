// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import java.util.logging.Handler;
import java.util.logging.Level;
import java.util.logging.LogRecord;
import java.util.logging.Logger;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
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
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.RobotModel;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;

/** Covers how a {@link SimWorld} is created, driven, scored in, and closed. */
@SuppressWarnings("deprecation") // Compares with the API that SimWorld replaces.
final class SimWorldLifecycleAndNativeFallbackTest {

  private static final RobotModel ARM_ROBOT =
      RobotModel.fromMjcfString(
          """
          <mujoco>
            <worldbody>
              <body name="robot">
                <freejoint/>
                <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.15" mass="45"/>
                <body name="lift" pos="0 0 0.3">
                  <joint name="j_lift" type="slide" axis="0 0 1" range="0 1"/>
                  <geom type="box" size="0.1 0.1 0.05" mass="5" contype="0"/>
                </body>
              </body>
            </worldbody>
            <contact><exclude body1="robot" body2="lift"/></contact>
            <actuator><position name="lift" joint="j_lift" kp="12000" kv="600"/></actuator>
          </mujoco>
          """,
          null,
          "robot");

  private record WithWarnings<T>(T value, List<String> warnings) {}

  private static <T> WithWarnings<T> recordWarnings(final Supplier<T> action) {
    List<String> warnings = new ArrayList<>();
    Handler handler =
        new Handler() {
          @Override
          public void publish(final LogRecord entry) {
            if (entry.getLevel().intValue() >= Level.WARNING.intValue()) {
              warnings.add(entry.getMessage());
            }
          }

          @Override
          public void flush() {}

          @Override
          public void close() {}
        };
    Logger logger = Logger.getLogger(SimWorld.class.getName());
    logger.addHandler(handler);
    logger.setUseParentHandlers(false);
    try {
      return new WithWarnings<>(action.get(), warnings);
    } finally {
      logger.setUseParentHandlers(true);
      logger.removeHandler(handler);
    }
  }

  private static SimWorldConfig config() {
    return new SimWorldConfig(new RobotSimConfig());
  }

  private static SimWorldConfig rebuiltArena() {
    return config().withGamePieceCount(6).withField(ArenaTestScenes.rebuiltField());
  }

  private static SimWorld openWithMujoco(final SimWorldConfig config) {
    return new SimWorld(config.withNativeRequired(true), NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  private static String messageOf(final Class<? extends Exception> type, final Runnable mistake) {
    return String.valueOf(assertThrows(type, mistake::run).getMessage());
  }

  // Creating a world

  @Test
  void missingLibraryLogsOneWarningAndRunsHeadless() {
    WithWarnings<SimWorld> opened = recordWarnings(() -> new SimWorld(config(), null));
    try (SimWorld world = opened.value();
        SimWorld headless = new SimWorld(config().withHeadless(true))) {
      assertFalse(world.isNativePhysicsActive());
      assertEquals(1, opened.warnings().size(), opened.warnings().toString());
      String warning = opened.warnings().getFirst();
      assertTrue(warning.contains("WITHOUT MuJoCo"), warning);
      assertTrue(warning.contains("gradlew run"), warning);
      assertTrue(warning.contains("withHeadless(true)"), warning);
      assertTrue(warning.contains("all robots except robot 0"), warning);

      ChassisVelocities speeds = new ChassisVelocities(2.0, 1.0, 0.5);
      world.setFieldRelativeChassisSpeeds(speeds);
      headless.setFieldRelativeChassisSpeeds(speeds);
      for (int i = 0; i < 50; i++) {
        world.simIterate();
        headless.simIterate();
        assertEquals(headless.getSnapshot(), world.getSnapshot());
      }
    }
  }

  @Test
  void headlessOnPurposeLogsNothing() {
    WithWarnings<SimWorld> opened = recordWarnings(() -> new SimWorld(config().withHeadless(true)));
    try (SimWorld world = opened.value()) {
      assertFalse(world.isNativePhysicsActive());
      assertEquals(List.of(), opened.warnings());
    }
  }

  @Test
  void requiredLibraryThatIsMissingOrBrokenThrows(@TempDir final Path folder) throws IOException {
    SimWorldConfig config = config().withNativeRequired(true);
    String missing = messageOf(IllegalStateException.class, () -> new SimWorld(config, null));
    assertTrue(missing.contains("withNativeRequired(true)"), missing);
    assertTrue(missing.contains("is missing"), missing);

    Path broken = Files.writeString(folder.resolve("libyaps_native.so"), "not a library");
    String message = messageOf(IllegalStateException.class, () -> new SimWorld(config, broken));
    assertTrue(message.contains("does not load"), message);
    assertTrue(message.contains(broken.toString()), message);
  }

  @Test
  void contradictingOptionsAreRejected() {
    String headless =
        messageOf(
            RobotSimConfigurationException.class,
            () -> new SimWorld(config().withHeadless(true).withNativeRequired(true)));
    assertTrue(headless.contains("withHeadless"), headless);

    SimWorldConfig custom = new SimWorldConfig(new RobotSimConfig().withRobotModel(ARM_ROBOT));
    String noMujoco = messageOf(IllegalStateException.class, () -> new SimWorld(custom, null));
    assertTrue(noMujoco.contains("withRobotModel"), noMujoco);
    String robots =
        messageOf(
            RobotSimConfigurationException.class,
            () -> new SimWorld(custom.withRobotCount(3), null));
    assertTrue(robots.contains("withRobotCount(3)"), robots);
  }

  // Driving

  @Test
  void theMujocoWorldMatchesTheEngineBitForBit() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    GamePieceVariationSpec variation = GamePieceVariationSpec.rebuiltProductionAndAging();
    RobotSimConfig robot = new RobotSimConfig().withGamePieceVariation(variation).withSeed(99L);
    SimWorldConfig arena =
        new SimWorldConfig(robot)
            .withNativeRequired(true)
            .withFieldOrigin(FieldOrigin.BLUE) // The frame of the engine.
            .withRobotCount(3)
            .withGamePieceCount(6)
            .withField(ArenaTestScenes.rebuiltField());
    try (SimWorld world = new SimWorld(arena, library);
        YapsWorld engine =
            YapsWorld.createArena(
                robot.toImmutableConfig(),
                library,
                3,
                6,
                ArenaTestScenes.RADIUS,
                ArenaTestScenes.MASS,
                List.of(),
                ArenaTestScenes.rebuiltField())) {
      for (int i = 0; i < 6; i++) {
        Translation3d from = new Translation3d(3.0 + i, 2.0, 0.6);
        assertEquals(i, world.getGamePieces().launch(from, new Translation3d(4.0, i, 3.0)));
        engine.launchGamePiece(i, 3.0 + i, 2.0, 0.6, 4.0, i, 3.0, 0.0, 0.0, 0.0);
      }
      for (int period = 0; period < 100; period++) {
        for (int i = 0; i < 3; i++) {
          double vx = i == 0 ? 3.0 : -2.0;
          world.getRobot(i).setFieldRelativeChassisSpeeds(new ChassisVelocities(vx, 0.5, 1.0));
          engine.setRobotHolonomicDriveTarget(i, vx, 0.5, 1.0);
        }
        world.simIterate();
        assertEquals(engine.stepRobotPeriod(), world.getSnapshot());
        for (int i = 0; i < 3; i++) {
          assertEquals(
              engine.robotPoseBlueOrigin(i).toPose3d().getTranslation(),
              world
                  .getRobot(i)
                  .getSimPose3d()
                  .getTranslation()
                  .plus(new Translation3d(0.0, 0.0, engine.robotOriginHeightMeters())));
        }
        List<Pose3d> pieces =
            engine.activeGamePiecePosesBlueOrigin().stream().map(pose -> pose.toPose3d()).toList();
        assertEquals(pieces, world.getGamePieces().getPoses(FieldOrigin.BLUE));
      }
    }
  }

  @Test
  void chassisSpeedsMoveTheRobotAlongTheField() {
    try (SimWorld world = new SimWorld(config().withHeadless(true).withRobotCount(2))) {
      world.setSimPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(90.0)));
      Pose2d other = world.getRobot(1).getSimPose();
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      iterate(world, 50);

      Pose2d end = world.getSimPose();
      assertEquals(1.0, world.getSimulationTime().in(Seconds), 1.0e-9);
      assertTrue(end.getX() > 4.2, "x = " + end.getX());
      assertEquals(4.0, end.getY(), 0.02);
      assertEquals(90.0, end.getRotation().getDegrees(), 1.0);
      assertEquals(end, world.getRobot(0).getSimPose());
      assertEquals(0.0, world.getSimPose3d().getZ(), 1.0e-9);
      assertEquals(other, world.getRobot(1).getSimPose());

      assertThrows(IllegalArgumentException.class, () -> world.getRobot(2));
    }
  }

  @Test
  void onlyMujocoMovesTheOtherRobots() {
    // The robots face the red wall, so their left is -Y.
    ChassisVelocities left = new ChassisVelocities(0.0, -1.0, 0.0);
    try (SimWorld live = openWithMujoco(config().withRobotCount(2));
        SimWorld headless = new SimWorld(config().withHeadless(true).withRobotCount(2))) {
      double start = live.getRobot(1).getSimPose().getY();
      Pose2d parked = headless.getRobot(1).getSimPose();
      live.getRobot(1).setFieldRelativeChassisSpeeds(left);
      headless.getRobot(1).setFieldRelativeChassisSpeeds(left);
      iterate(live, 50);
      iterate(headless, 50);
      double travel = start - live.getRobot(1).getSimPose().getY();
      assertTrue(travel > 0.7 && travel < 1.0, "travel " + travel);
      assertEquals(parked, headless.getRobot(1).getSimPose());
      assertThrows(IllegalStateException.class, () -> live.getRobot(1).getDriveStatorCurrent(0));
    }
  }

  @Test
  void placingTheRobotOnTheCarpetKeepsItThere() {
    try (SimWorld world = openWithMujoco(config())) {
      Pose3d start = new Pose3d(5.0, 3.0, 0.0, new Rotation3d(0.0, 0.0, 1.0));
      world.setSimPose(start, true);
      assertEquals(0.0, world.getSimPose3d().getZ(), 1.0e-9);
      iterate(world, 50);
      Pose3d end = world.getSimPose3d();
      assertEquals(0.0, start.getTranslation().getDistance(end.getTranslation()), 0.01);
      assertEquals(1.0, end.getRotation().getZ(), 0.01);
    }
  }

  @Test
  void stopEndsTheMotionOfTheRobot() {
    try (SimWorld world = new SimWorld(config().withHeadless(true))) {
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(3.0, 0.0, 0.0));
      iterate(world, 50);
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities());
      world.stop();
      double x = world.getSimPose().getX();
      iterate(world, 10);
      assertEquals(x, world.getSimPose().getX(), 0.005);
    }
  }

  @Test
  void aCustomRobotMovesItsMechanismsThroughSimRobot() {
    try (SimWorld world =
        openWithMujoco(new SimWorldConfig(new RobotSimConfig().withRobotModel(ARM_ROBOT)))) {
      SimRobot robot = world.getRobot(0);
      double startX = world.getSimPose().getX();
      robot.setMotorCommand("lift", 0.6);
      robot.setFieldRelativeChassisSpeeds(new ChassisVelocities(-1.5, 0.0, 0.0));
      iterate(world, 75);
      assertEquals(0.6, robot.getJointPosition("j_lift"), 0.02);
      assertEquals(0.0, robot.getJointVelocity("j_lift"), 0.05);
      assertTrue(world.getSimPose().getX() < startX - 1.0);
      assertThrows(IllegalArgumentException.class, () -> robot.setMotorCommand("lfit", 0.0));
    }
  }

  /** The root body's origin is 0.1 m above the carpet here, and the poses must not show it. */
  @Test
  void componentPosesAreMeasuredFromTheFloorUnderTheRobot() {
    RobotModel raised =
        RobotModel.fromMjcfString(
                """
                <mujoco><worldbody><body name="robot"><freejoint/>
                  <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.05" mass="45"/>
                  <body name="lift" pos="0 0 0.2">
                    <joint name="j_lift" type="slide" axis="0 0 1" range="0 1"/>
                    <geom type="box" size="0.1 0.1 0.05" mass="5" contype="0"/>
                  </body>
                  <body name="sensor" pos="0.3 0 0.4"><geom size="0.02" mass="0.1"/></body>
                </body></worldbody>
                <contact><exclude body1="robot" body2="lift"/></contact>
                <actuator><position name="lift" joint="j_lift" kp="12000" kv="600"/></actuator>
                </mujoco>
                """,
                null,
                "robot")
            .withOriginHeightMeters(0.1);
    try (SimWorld world =
        openWithMujoco(new SimWorldConfig(new RobotSimConfig().withRobotModel(raised)))) {
      SimRobot robot = world.getRobot(0);
      assertEquals(List.of("lift", "sensor"), robot.getComponentBodyNames());
      // Robot code may publish telemetry before the first step.
      assertComponents(robot);
      robot.setMotorCommand("lift", 0.6);
      robot.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0.5, 1.0));
      iterate(world, 75);
      assertTrue(robot.getJointPosition("j_lift") > 0.5);
      assertComponents(robot);

      // Without a step in between, the components have to move along with the robot.
      world.setSimPose(new Pose3d(6.0, 3.0, 0.5, new Rotation3d(0.0, 0.0, 2.0)), true);
      assertEquals(6.0, robot.getSimPose3d().getX(), 1.0e-9);
      assertComponents(robot);
    }
  }

  private static void assertComponents(final SimRobot robot) {
    List<Pose3d> poses = robot.getComponentPoses();
    assertEquals(2, poses.size());
    double liftHeight = 0.3 + robot.getJointPosition("j_lift");
    assertPose(new Pose3d(0.0, 0.0, liftHeight, Rotation3d.ZERO), poses.get(0));
    assertPose(new Pose3d(0.3, 0.0, 0.5, Rotation3d.ZERO), poses.get(1));
  }

  private static void assertPose(final Pose3d expected, final Pose3d actual) {
    assertEquals(
        0.0, expected.getTranslation().getDistance(actual.getTranslation()), 1.0e-6, "" + actual);
    assertEquals(
        0.0, actual.getRotation().relativeTo(expected.getRotation()).getAngle(), 1.0e-6, "angle");
  }

  @Test
  void theBuiltInChassisHasNoComponents() {
    try (SimWorld world = openWithMujoco(config().withRobotCount(2))) {
      for (int i = 0; i < 2; i++) {
        assertEquals(List.of(), world.getRobot(i).getComponentBodyNames());
        assertEquals(List.of(), world.getRobot(i).getComponentPoses());
      }
    }
  }

  @Test
  void centerRedTurnsRobotsAndGamePiecesAroundTheMiddleOfTheField() {
    SimWorldConfig rebuilt =
        config()
            .withHeadless(true)
            .withSeasonField("rebuilt")
            .withGamePieceCount(1)
            .withFieldOrigin(FieldOrigin.BLUE);
    try (SimWorld world = new SimWorld(rebuilt)) {
      world.setSimPose(new Pose2d(12.27, 6.0, Rotation2d.fromDegrees(150.0)));
      Pose3d robot = world.getRobot(0).getSimPose3d(FieldOrigin.CENTER_RED);
      assertEquals(8.27024 - 12.27, robot.getX(), 1.0e-9);
      assertEquals(4.03479 - 6.0, robot.getY(), 1.0e-9);
      assertEquals(0.0, robot.getZ(), 1.0e-9);
      assertEquals(Math.toRadians(-30.0), robot.getRotation().getZ(), 1.0e-9);
      assertEquals(List.of(robot), world.getRobotPoses(FieldOrigin.CENTER_RED));

      world.getGamePieces().place(0, new Translation3d(2.0, 1.0, 0.5));
      Pose3d piece = world.getGamePieces().getPoses(FieldOrigin.CENTER_RED).getFirst();
      assertEquals(8.27024 - 2.0, piece.getX(), 1.0e-9);
      assertEquals(4.03479 - 1.0, piece.getY(), 1.0e-9);
      assertEquals(0.5, piece.getZ(), 1.0e-9);
    }
  }

  // Game pieces

  @Test
  void launchUsesFreePiecesUntilNoneAreLeft() {
    try (SimWorld world = new SimWorld(config().withHeadless(true).withGamePieceCount(3))) {
      SimGamePieces pieces = world.getGamePieces();
      Translation3d from = new Translation3d(2.0, 2.0, 0.6);
      Translation3d velocity = new Translation3d(1.0, 0.0, 2.0);
      assertEquals(3, pieces.getCount());
      assertEquals(List.of(), pieces.getPoses(FieldOrigin.BLUE));

      pieces.place(1, new Translation3d(4.0, 4.0, 0.1));
      assertEquals(0, pieces.launch(from, velocity));
      assertEquals(2, pieces.launch(from, velocity));
      assertEquals(-1, pieces.launch(from, velocity));
      pieces.park(1);
      assertFalse(pieces.isActive(1));
      assertEquals(1, pieces.launch(from, velocity));
      assertEquals(3, pieces.getPoses(FieldOrigin.BLUE).size());
      assertThrows(IllegalArgumentException.class, () -> pieces.park(3));
    }
  }

  @Test
  void everyScoreBelongsToTheAllianceOfItsFunnel() {
    // The funnels of a field are measured from the blue origin.
    try (SimWorld world = openWithMujoco(rebuiltArena().withFieldOrigin(FieldOrigin.BLUE))) {
      SimGamePieces pieces = world.getGamePieces();
      List<ArenaFieldSpec.HubFunnel> funnels = ArenaTestScenes.rebuiltField().funnels();
      Translation3d down = new Translation3d(0.0, 0.0, -1.0);
      int blue = pieces.launch(above(funnels.get(0)), down);
      int red = pieces.launch(above(funnels.get(1)), down);
      int onCarpet = pieces.launch(new Translation3d(8.0, 2.0, 0.5), down);

      List<ScoredGamePiece> scored = new ArrayList<>();
      for (int i = 0; i < 100; i++) {
        world.simIterate();
        scored.addAll(pieces.pollScored());
      }
      assertEquals(2, scored.size(), scored.toString());
      assertEquals(
          Set.of(
              new ScoredGamePiece(blue, AllianceColor.BLUE),
              new ScoredGamePiece(red, AllianceColor.RED)),
          Set.copyOf(scored));
      assertFalse(pieces.isActive(blue));
      assertFalse(pieces.isActive(red));
      assertTrue(pieces.isActive(onCarpet));
      assertEquals(List.of(), pieces.pollScored());
    }
  }

  private static Translation3d above(final ArenaFieldSpec.HubFunnel funnel) {
    return new Translation3d(funnel.xCenter(), funnel.yCenter(), funnel.rimHeightM() + 0.3);
  }

  // Telemetry and closing

  private static final class CountingSink implements SimWorldTelemetrySink {
    private @Nullable SimWorld lastWorld;
    private int published;
    private int closed;

    @Override
    public void publish(final SimWorld world) {
      lastWorld = world;
      published++;
    }

    @Override
    public void close() {
      closed++;
    }
  }

  @Test
  void theSinkPublishesOnRequestAndClosesWithTheWorld() {
    CountingSink sink = new CountingSink();
    SimWorld world = new SimWorld(config().withHeadless(true).withTelemetrySink(sink));
    iterate(world, 5);
    assertEquals(0, sink.published);
    world.updateTelemetry();
    assertEquals(1, sink.published);
    assertSame(world, sink.lastWorld);

    world.close();
    assertDoesNotThrow(world::close);
    assertEquals(1, sink.closed);
    assertThrows(IllegalStateException.class, world::simIterate);
    assertThrows(IllegalStateException.class, world::updateTelemetry);
  }

  @Test
  void namedTelemetryWithoutTheAdaptersModuleWarns() {
    WithWarnings<SimWorld> opened =
        recordWarnings(
            () ->
                new SimWorld(
                    config().withHeadless(true).withTelemetry("YAPS", TelemetryVerbosity.LOW)));
    try (SimWorld world = opened.value()) {
      assertDoesNotThrow(world::updateTelemetry);
      assertEquals(1, opened.warnings().size());
      assertTrue(opened.warnings().getFirst().contains("yaps-adapters"));
    }
  }
}
