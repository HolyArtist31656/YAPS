// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Volts;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArraySubscriber;
import org.wpilib.networktables.Topic;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.runtime.SimRobot;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.RobotModel;
import yaps.core.telemetry.TelemetryVerbosity;

/** Verifies which topics each {@link TelemetryVerbosity} creates and what they contain. */
final class SimWorldTelemetryVerbosityTest {

  private static final Set<String> LOW = Set.of("RobotPoseBlueOrigin", "BatteryVoltageVolts");

  private static final Set<String> MID =
      plus(
          LOW,
          "RobotPosesBlueOrigin",
          "NpcRobotPosesBlueOrigin",
          "RobotComponentPoses",
          "GamePiecesBlueOrigin",
          "ProjectilesBlueOrigin",
          "SupplyCurrentAmps",
          "BrownedOut");

  private static final Set<String> HIGH =
      plus(
          MID,
          "FlexingFieldPanelsBlueOrigin",
          "MaxPerimeterFlexMm",
          "MaxFunnelFlexDeg",
          "ActiveContacts",
          "MujocoNativeActive",
          "PeakMotorTempCelsius",
          "SimulationTimeSeconds",
          "ImuAccelXMpsSq",
          "ImuAccelYMpsSq",
          "ImuAccelZMpsSq",
          "ImuGyroXRadPerSec",
          "ImuGyroYRadPerSec",
          "ImuGyroZRadPerSec");

  private NetworkTableInstance networkTables;

  private static Set<String> plus(final Set<String> base, final String... more) {
    Set<String> all = new TreeSet<>(base);
    all.addAll(Arrays.asList(more));
    return all;
  }

  @BeforeEach
  void openNetworkTables() {
    networkTables = NetworkTableInstance.create();
  }

  @AfterEach
  void closeNetworkTables() {
    networkTables.close();
  }

  private static Set<String> topicNames(final NetworkTableInstance instance, final String table) {
    String prefix = "/" + table + "/";
    return Arrays.stream(instance.getTopics(prefix))
        .filter(Topic::exists)
        .map(topic -> topic.getName().substring(prefix.length()))
        .collect(Collectors.toCollection(TreeSet::new));
  }

  private SimWorldTelemetryConfig telemetry(final TelemetryVerbosity verbosity) {
    return new SimWorldTelemetryConfig()
        .withTelemetryVerbosity(verbosity)
        .withNetworkTableInstance(networkTables);
  }

  private static SimWorldConfig arena() {
    return new SimWorldConfig(new RobotSimConfig()).withRobotCount(3).withGamePieceCount(4);
  }

  private static SimWorld headless(final SimWorldTelemetryConfig telemetry) {
    return new SimWorld(
        arena().withHeadless(true).withTelemetrySink(new SimWorldTelemetry(telemetry)));
  }

  private Pose3d pose(final String name) {
    return networkTables
        .getTable("YAPS")
        .getStructTopic(name, Pose3d.struct)
        .subscribe(new Pose3d())
        .get();
  }

  private Pose3d[] poses(final String name) {
    return networkTables
        .getTable("YAPS")
        .getStructArrayTopic(name, Pose3d.struct)
        .subscribe(new Pose3d[0])
        .get();
  }

  private double number(final String name) {
    return networkTables.getTable("YAPS").getDoubleTopic(name).subscribe(Double.NaN).get();
  }

  @Test
  void eachLevelCreatesExactlyItsTopics() {
    for (TelemetryVerbosity verbosity : TelemetryVerbosity.values()) {
      Set<String> expected =
          switch (verbosity) {
            case LOW -> LOW;
            case MID -> MID;
            case HIGH -> HIGH;
          };
      try (SimWorld world = headless(telemetry(verbosity))) {
        world.simIterate();
        world.updateTelemetry();
        assertEquals(expected, topicNames(networkTables, "YAPS"), verbosity.toString());
      }
      assertEquals(Set.of(), topicNames(networkTables, "YAPS"), "after closing");
    }
  }

  @Test
  void centerOriginDropsTheSuffixAndMovesThePoses() {
    try (SimWorld world =
        headless(telemetry(TelemetryVerbosity.HIGH).withFieldOrigin(FieldOrigin.CENTER))) {
      world.getGamePieces().place(0, new Translation3d(8.27, 4.0, 0.1));
      world.updateTelemetry();
      assertEquals(
          HIGH.stream()
              .map(name -> name.replace("BlueOrigin", ""))
              .collect(Collectors.toCollection(TreeSet::new)),
          topicNames(networkTables, "YAPS"));
      assertEquals(world.getRobotPoses(FieldOrigin.CENTER).getFirst(), pose("RobotPose"));
      assertEquals(world.getSimPose().getX() - 8.27, pose("RobotPose").getX(), 0.01);
      assertEquals(0.0, poses("GamePieces")[0].getX(), 0.01);
    }
  }

  /** Turns a Blue-origin pose by 180 degrees around the middle of the 2026 field. */
  private static Pose3d turned(final Pose3d blue) {
    return new Pose3d(
        8.27 - blue.getX(),
        4.035 - blue.getY(),
        blue.getZ(),
        blue.getRotation().rotateBy(new Rotation3d(0.0, 0.0, Math.PI)));
  }

  private static void assertTurned(
      final List<Pose3d> blue, final Pose3d[] published, final String name) {
    assertEquals(blue.size(), published.length, name);
    assertTrue(published.length > 0, name + " is empty");
    for (int i = 0; i < published.length; i++) {
      Pose3d expected = turned(blue.get(i));
      assertEquals(
          0.0, expected.getTranslation().getDistance(published[i].getTranslation()), 1.0e-9, name);
      // The same rotation has two quaternions with opposite signs.
      double sameRotation =
          expected.getRotation().getQuaternion().dot(published[i].getRotation().getQuaternion());
      assertEquals(1.0, Math.abs(sameRotation), 1.0e-9, name);
    }
  }

  @Test
  void centerRedNamesAndTurnsAllFieldPoses() {
    SimWorldTelemetryConfig telemetry =
        telemetry(TelemetryVerbosity.HIGH).withFieldOrigin(FieldOrigin.CENTER_RED);
    SimWorldConfig config =
        arena().withSeasonField("rebuilt").withTelemetrySink(new SimWorldTelemetry(telemetry));
    try (SimWorld world = new SimWorld(config)) {
      Assumptions.assumeTrue(world.isNativePhysicsActive(), "needs MuJoCo");
      world.setSimPose(new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30.0)));
      world.getGamePieces().place(0, new Translation3d(8.0, 1.0, 0.1));
      world.launchProjectile(
          new ProjectileAerodynamicsModel.ProjectileFlightState(
              new AerodynamicVector(6.0, 3.0, 1.0),
              new AerodynamicVector(1.0, 0.0, 4.0),
              new AerodynamicVector(0.0, 0.0, 0.0)));
      for (int i = 0; i < 3; i++) {
        world.simIterate();
      }
      world.updateTelemetry();

      assertEquals(
          HIGH.stream()
              .map(name -> name.replace("BlueOrigin", "CenterRed"))
              .collect(Collectors.toCollection(TreeSet::new)),
          topicNames(networkTables, "YAPS"));
      List<Pose3d> robots = world.getRobotPoses(FieldOrigin.BLUE);
      assertTurned(robots.subList(0, 1), new Pose3d[] {pose("RobotPoseCenterRed")}, "RobotPose");
      assertTurned(robots, poses("RobotPosesCenterRed"), "RobotPoses");
      assertTurned(robots.subList(1, 3), poses("NpcRobotPosesCenterRed"), "NpcRobotPoses");
      assertTurned(
          world.getGamePieces().getPoses(FieldOrigin.BLUE),
          poses("GamePiecesCenterRed"),
          "GamePieces");
      assertTurned(
          world.getProjectilePoses(FieldOrigin.BLUE), poses("ProjectilesCenterRed"), "Projectiles");
      assertTurned(
          world.getFieldPanelPoses(FieldOrigin.BLUE),
          poses("FlexingFieldPanelsCenterRed"),
          "FlexingFieldPanels");
      assertEquals(5.27, pose("RobotPoseCenterRed").getX(), 0.02);
      assertEquals(2.035, pose("RobotPoseCenterRed").getY(), 0.02);
      assertEquals(Math.toRadians(-150.0), pose("RobotPoseCenterRed").getRotation().getZ(), 0.02);
    }
  }

  @Test
  void centerRedLeavesComponentPosesRelativeToTheRobot() {
    Path library = Path.of(System.getProperty("yaps.native.library", "missing"));
    Assumptions.assumeTrue(Files.isRegularFile(library), "needs MuJoCo");
    SimWorldTelemetryConfig telemetry =
        telemetry(TelemetryVerbosity.MID).withFieldOrigin(FieldOrigin.CENTER_RED);
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig().withRobotModel(robotWithLiftAndArm()))
            .withTelemetrySink(new SimWorldTelemetry(telemetry));
    try (SimWorld world = new SimWorld(config)) {
      world.setSimPose(new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30.0)));
      world.simIterate();
      world.updateTelemetry();
      assertTrue(topicNames(networkTables, "YAPS").contains("RobotComponentPoses"));
      Pose3d[] published = poses("RobotComponentPoses");
      assertArrayEquals(world.getRobot(0).getComponentPoses().toArray(Pose3d[]::new), published);
      // The lift is above the middle of the robot, and the arm is 0.2 m in front of it.
      assertEquals(0.0, published[0].getX(), 0.01);
      assertEquals(0.0, published[0].getY(), 0.01);
      assertEquals(0.0, published[0].getRotation().getZ(), 0.01);
      assertEquals(0.2, published[1].getX(), 0.01);
    }
  }

  @Test
  void updateTelemetryPublishesTheStateOfTheWorld() {
    try (SimWorld world = headless(telemetry(TelemetryVerbosity.HIGH))) {
      world.setSimPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(30.0)));
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 1.0, 0.0));
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      int piece =
          world.getGamePieces().launch(new Translation3d(5.0, 2.0, 0.5), Translation3d.ZERO);
      world.updateTelemetry();

      Pose3d robot = pose("RobotPoseBlueOrigin");
      assertEquals(world.getSimPose3d(), robot);
      assertTrue(robot.getX() > 3.3, "x = " + robot.getX());
      assertEquals(0.0, robot.getZ(), 1.0e-9);
      double volts = number("BatteryVoltageVolts");
      assertEquals(world.getBatteryVoltage().in(Volts), volts);
      assertTrue(volts > 9.0 && volts < 13.5, "battery " + volts);

      Pose3d[] robots = poses("RobotPosesBlueOrigin");
      assertEquals(3, robots.length);
      assertEquals(robot, robots[0]);
      assertArrayEquals(
          Arrays.copyOfRange(robots, 1, robots.length), poses("NpcRobotPosesBlueOrigin"));
      assertEquals(0, piece);
      assertEquals(1, poses("GamePiecesBlueOrigin").length);
      assertEquals(world.getSnapshot().totalSupplyCurrentAmps(), number("SupplyCurrentAmps"));
      assertTrue(number("SupplyCurrentAmps") > 0.0);
      assertEquals(world.getSnapshot().imuSample().accelZMpsSq(), number("ImuAccelZMpsSq"));
      assertEquals(9.8, number("ImuAccelZMpsSq"), 1.0);
    }
  }

  @Test
  void gamePiecesPublishAtTheirOwnPeriod() {
    SimWorldTelemetryConfig slow =
        telemetry(TelemetryVerbosity.MID).withGamePiecePeriod(Milliseconds.of(100.0));
    try (SimWorld world = headless(slow);
        StructArraySubscriber<Pose3d> pieces =
            networkTables
                .getTable("YAPS")
                .getStructArrayTopic("GamePiecesBlueOrigin", Pose3d.struct)
                .subscribe(
                    new Pose3d[0], PubSubOption.KEEP_DUPLICATES, PubSubOption.pollStorage(100))) {
      for (int i = 0; i < 50; i++) {
        // Moves every period, so no update is dropped as a duplicate.
        world.getGamePieces().place(0, new Translation3d(1.0 + 0.1 * i, 2.0, 0.1));
        world.simIterate();
        world.updateTelemetry();
      }
      // One second of simulated time at 100 ms.
      assertEquals(10, pieces.readQueue().length);
    }
  }

  @Test
  void namedTelemetryFindsNetworkTablesByItself() {
    NetworkTableInstance shared = NetworkTableInstance.getDefault();
    SimWorldConfig config =
        arena().withHeadless(true).withTelemetry("AutoDiscovered", TelemetryVerbosity.MID);
    try (SimWorld world = new SimWorld(config)) {
      world.updateTelemetry();
      assertEquals(MID, topicNames(shared, "AutoDiscovered"));
      try (var robot =
          shared
              .getTable("AutoDiscovered")
              .getStructTopic("RobotPoseBlueOrigin", Pose3d.struct)
              .subscribe(new Pose3d())) {
        assertEquals(world.getSimPose3d(), robot.get());
      }
    }
    assertEquals(Set.of(), topicNames(shared, "AutoDiscovered"));
  }

  private static double[] flatten(final Pose3d... poses) {
    return Arrays.stream(poses)
        .flatMapToDouble(
            pose ->
                Arrays.stream(
                    new double[] {
                      pose.getX(),
                      pose.getY(),
                      pose.getZ(),
                      pose.getRotation().getX(),
                      pose.getRotation().getY(),
                      pose.getRotation().getZ()
                    }))
        .toArray();
  }

  /** Existing AdvantageScope layouts must show the same after the switch to SimWorld. */
  @Test
  @SuppressWarnings("deprecation") // Compares with the class that SimWorldTelemetry replaces.
  void topicsMatchTheEarlierTelemetryClass() {
    ArenaFieldSpec field = ArenaFieldSpec.rebuilt2026Default(16.54, 8.07);
    RobotSimConfig robot = new RobotSimConfig();
    NetworkTable before = networkTables.getTable("Before");
    // The earlier class has no Center/Red topics.
    for (FieldOrigin origin : List.of(FieldOrigin.BLUE, FieldOrigin.CENTER)) {
      SimWorldTelemetryConfig telemetry =
          telemetry(TelemetryVerbosity.HIGH).withFieldOrigin(origin);
      try (SimWorld world =
              new SimWorld(
                  arena().withField(field).withTelemetrySink(new SimWorldTelemetry(telemetry)));
          YapsAdvantageScopeTelemetry earlier = YapsAdvantageScopeTelemetry.create(before)) {
        Assumptions.assumeTrue(world.isNativePhysicsActive(), "needs MuJoCo");
        try (YapsWorld engine =
            YapsWorld.createArena(
                robot.toImmutableConfig(),
                Path.of(System.getProperty("yaps.native.library")),
                3,
                4,
                0.075,
                0.215,
                List.of(),
                field)) {
          world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-3.0, 0.0, 0.0));
          engine.setHolonomicDriveTarget(-3.0, 0.0, 0.0);
          YapsWorldSnapshot last = engine.stepRobotPeriod();
          world.simIterate();
          for (int i = 0; i < 59; i++) {
            world.simIterate();
            last = engine.stepRobotPeriod();
          }
          world.updateTelemetry();
          earlier.publishArena(engine, last);
        }
        Set<String> shared = topicNames(networkTables, "Before");
        shared.retainAll(topicNames(networkTables, "YAPS"));
        assertEquals(
            HIGH.size() - 8,
            shared.size(),
            "all but BrownedOut, SimulationTimeSeconds and six IMU topics");
        for (String name : shared) {
          assertSameContent(before, name);
        }
      }
    }
  }

  private static RobotModel robotWithLiftAndArm() {
    return RobotModel.fromMjcfString(
            """
                <mujoco><worldbody><body name="robot"><freejoint/>
                  <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.05" mass="45"/>
                  <body name="lift" pos="0 0 0.2">
                    <joint name="j_lift" type="slide" axis="0 0 1" range="0 1"/>
                    <geom type="box" size="0.1 0.1 0.05" mass="5" contype="0"/>
                    <body name="arm" pos="0.2 0 0">
                      <joint name="j_arm" type="hinge" axis="0 1 0"/>
                      <geom type="box" size="0.1 0.02 0.02" mass="1" contype="0"/>
                    </body>
                  </body>
                </body></worldbody>
                <contact>
                  <exclude body1="robot" body2="lift"/><exclude body1="robot" body2="arm"/>
                </contact>
                <actuator>
                  <position name="lift" joint="j_lift" kp="12000" kv="600"/>
                  <position name="arm" joint="j_arm" kp="100" kv="4"/>
                </actuator></mujoco>
                """,
            null,
            "robot")
        .withOriginHeightMeters(0.1);
  }

  @Test
  @SuppressWarnings("deprecation") // Compares with the class that SimWorldTelemetry replaces.
  void customRobotPublishesItsComponentPoses() {
    RobotModel model = robotWithLiftAndArm();
    NetworkTable before = networkTables.getTable("Before");
    for (TelemetryVerbosity verbosity : List.of(TelemetryVerbosity.MID, TelemetryVerbosity.HIGH)) {
      Path library = Path.of(System.getProperty("yaps.native.library", "missing"));
      Assumptions.assumeTrue(Files.isRegularFile(library), "needs MuJoCo");
      SimWorldConfig config =
          new SimWorldConfig(new RobotSimConfig().withRobotModel(model))
              .withTelemetrySink(new SimWorldTelemetry(telemetry(verbosity)));
      try (SimWorld world = new SimWorld(config);
          YapsAdvantageScopeTelemetry earlier = YapsAdvantageScopeTelemetry.create(before)) {
        SimRobot robot = world.getRobot(0);
        robot.setMotorCommand("lift", 0.5);
        robot.setMotorCommand("arm", -1.0);
        robot.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0.5, 1.0));
        for (int i = 0; i < 75; i++) {
          world.simIterate();
        }
        world.updateTelemetry();
        earlier.publish(world.getSnapshot());

        Pose3d[] published = poses("RobotComponentPoses");
        assertEquals(List.of("lift", "arm"), robot.getComponentBodyNames());
        assertArrayEquals(robot.getComponentPoses().toArray(Pose3d[]::new), published);
        assertEquals(2, published.length);
        double height = 0.3 + robot.getJointPosition("j_lift");
        assertTrue(height > 0.7, "lift at " + height);
        assertEquals(height, published[0].getZ(), 1.0e-6);
        assertEquals(0.2, published[1].getX(), 1.0e-6);
        assertEquals(
            robot.getJointPosition("j_arm"), published[1].getRotation().getY(), 1.0e-6, "arm");
        assertSameContent(before, "RobotComponentPoses");
      }
    }
  }

  private void assertSameContent(final NetworkTable before, final String name) {
    NetworkTable after = networkTables.getTable("YAPS");
    String type = after.getTopic(name).getTypeString();
    assertEquals(before.getTopic(name).getTypeString(), type, name);
    if (type.equals("struct:Pose3d[]")) {
      Pose3d[] expected =
          before.getStructArrayTopic(name, Pose3d.struct).subscribe(new Pose3d[0]).get();
      assertArrayEquals(flatten(expected), flatten(poses(name)), 1.0e-9, name);
      // This world has no custom robot. customRobotPublishesItsComponentPoses() covers one.
      assertTrue(
          name.startsWith("GamePieces")
              || name.startsWith("Projectiles")
              || name.equals("RobotComponentPoses")
              || expected.length > 0,
          name + " is empty");
    } else if (type.equals("struct:Pose3d")) {
      Pose3d expected = before.getStructTopic(name, Pose3d.struct).subscribe(new Pose3d()).get();
      assertArrayEquals(flatten(expected), flatten(pose(name)), 1.0e-9, name);
    } else {
      assertEquals(before.getValue(name).getValue(), after.getValue(name).getValue(), name);
    }
  }
}
