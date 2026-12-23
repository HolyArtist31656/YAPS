// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.junit.jupiter.api.io.TempDir;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.RobotModel;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Drives a robot from its own MJCF through {@link YapsWorld}. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class CustomRobotModelTest {

  /** A 10 cm tetrahedron. */
  private static final String TETRAHEDRON_OBJ =
      """
      v 0 0 0
      v 0.1 0 0
      v 0 0.1 0
      v 0 0 0.1
      f 1 3 2
      f 1 2 4
      f 1 4 3
      f 2 3 4
      """;

  @TempDir static Path folder;

  private static Path nativeLibrary;

  @BeforeAll
  static void writeRobotFolder() throws IOException {
    nativeLibrary = NativeLibraryTestSupport.requireMujoco();
    Files.createDirectories(folder.resolve("meshes"));
    Files.writeString(folder.resolve("meshes/claw.obj"), TETRAHEDRON_OBJ);
    Files.writeString(folder.resolve("robot.xml"), robotXml(0.0, ""));
  }

  /**
   * An elevator with a wrist and a claw. The file has its own floor, uses degrees, and starts the
   * robot somewhere else, none of which may reach the arena.
   */
  private static String robotXml(final double originHeight, final String moreActuators) {
    return """
    <mujoco>
      <compiler angle="degree" meshdir="meshes"/>
      <option integrator="RK4" timestep="0.005"/>
      <asset><mesh name="claw" file="claw.obj"/></asset>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="robot" pos="7 7 7" euler="0 0 90">
          <freejoint name="robot"/>
          <geom type="box" size="0.35 0.35 0.05" pos="0 0 %1$f" mass="40"/>
          <body name="carriage" pos="0 0 %2$f">
            <joint name="j_elevator" type="slide" axis="0 0 1" range="0 1"/>
            <geom type="box" size="0.1 0.1 0.05" mass="5" contype="0"/>
            <body name="wrist" pos="0.2 0 0">
              <joint name="j_wrist" type="hinge" axis="0 1 0" range="-90 90" armature="0.01"/>
              <geom type="box" size="0.1 0.02 0.02" mass="2" contype="0"/>
              <geom type="mesh" mesh="claw" mass="0.5" contype="0"/>
            </body>
          </body>
        </body>
      </worldbody>
      <contact>
        <exclude body1="robot" body2="carriage"/>
        <exclude body1="robot" body2="wrist"/>
      </contact>
      <actuator>
        <position name="elevator" joint="j_elevator" kp="12000" kv="600"/>
        <position name="wrist" joint="j_wrist" kp="100" kv="4"/>
        %3$s
      </actuator>
    </mujoco>
    """
        .formatted(0.15 - originHeight, 0.25 - originHeight, moreActuators);
  }

  private static RobotSimulationConfig config(final double chassisMassKg) {
    return RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.COLSON_PERFORMA_WORN, chassisMassKg, 0.55)
        .withDriveCurrentLimits(120.0, 100.0)
        .build();
  }

  private static YapsWorld open(final RobotModel robot) {
    return YapsWorld.create(config(50.0), nativeLibrary, robot);
  }

  private static YapsWorldSnapshot step(final YapsWorld world, final int periods) {
    YapsWorldSnapshot last = world.stepRobotPeriod();
    for (int i = 1; i < periods; i++) {
      last = world.stepRobotPeriod();
    }
    return last;
  }

  @Test
  void robotLoadsFromItsFolderAndRestsOnItsWheels() {
    try (YapsWorld world = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
      assertEquals(Set.of("elevator", "wrist"), world.motorNames());
      assertEquals(Set.of("j_elevator", "j_wrist"), world.jointNames());

      var pose = step(world, 50).robotPoseBlueOrigin();
      assertEquals(2.0, pose.xMeters(), 1e-3);
      assertEquals(0.5 * world.fieldManifest().fieldWidthMeters(), pose.yMeters(), 1e-3);
      assertEquals(0.0, pose.zMeters(), 0.005);
      assertEquals(1.0, pose.qw(), 1e-3);
      // Mechanism bodies are not field panels.
      assertTrue(world.flexingFieldPanelPosesBlueOrigin().isEmpty());
    }
  }

  @Test
  void motorCommandsMoveJointsWhileDrivingAndHoldUntilChanged() {
    try (YapsWorld world = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
      assertEquals(0.0, world.jointPosition("j_elevator"));
      world.setMotorCommand("elevator", 0.5);
      world.setMotorCommand("wrist", 1.0);
      world.setHolonomicDriveTarget(2.0, 1.0, 0.0);
      var pose = step(world, 75).robotPoseBlueOrigin();
      assertEquals(0.5, world.jointPosition("j_elevator"), 0.02);
      assertEquals(1.0, world.jointPosition("j_wrist"), 0.1);
      assertEquals(0.0, world.jointVelocity("j_elevator"), 0.02);
      assertTrue(pose.xMeters() > 4.0, () -> "drove to x = " + pose.xMeters());

      world.setMotorCommand("elevator", 0.1);
      step(world, 75);
      assertEquals(0.1, world.jointPosition("j_elevator"), 0.02);
      assertEquals(1.0, world.jointPosition("j_wrist"), 0.1);
    }
  }

  /** Peak forward acceleration is traction / mass, whatever chassis mass the config names. */
  @Test
  void tractionFollowsFromTheMassOfTheWholeRobot() {
    double expected = SwerveWheelPreset.COLSON_PERFORMA_WORN.staticFrictionLongitudinal() * 9.80665;
    for (double configuredMass : new double[] {20.0, 60.0}) {
      try (YapsWorld world =
          YapsWorld.create(
              config(configuredMass),
              nativeLibrary,
              RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
        step(world, 10);
        world.setHolonomicDriveTarget(4.0, 0.0, 0.0);
        double peak = 0.0;
        for (int i = 0; i < 5; i++) {
          peak = Math.max(peak, world.stepRobotPeriod().imuSample().accelXMpsSq());
        }
        assertEquals(expected, peak, 0.1 * expected, "chassisMassKilograms=" + configuredMass);
      }
    }
  }

  /** A robot of a 40 kg base and a 20 kg weight, without mechanisms. */
  private static RobotModel weighted(final boolean separateBody, final double weightHeight) {
    String weight =
        "<geom type=\"box\" size=\"0.1 0.1 0.05\" pos=\"0 0 %f\" mass=\"20\"/>"
            .formatted(weightHeight);
    return RobotModel.fromMjcfString(
        """
        <mujoco><worldbody><body name="robot"><freejoint/>
          <geom type="box" size="0.3 0.3 0.05" pos="0 0 0.15" mass="40"/>
          %s
        </body></worldbody></mujoco>
        """
            .formatted(separateBody ? "<body name=\"weight\">" + weight + "</body>" : weight),
        null,
        "robot");
  }

  /**
   * MuJoCo pushes at the center of the root body alone, which the drive has to make up for. The
   * paths are not identical, because contact softness and air drag depend on the single bodies.
   */
  @Test
  void splittingTheRobotIntoBodiesDoesNotChangeHowItDrives() {
    try (YapsWorld one = open(weighted(false, 0.5));
        YapsWorld two = open(weighted(true, 0.5))) {
      double largestPitch = 0.0;
      double largestDifference = 0.0;
      for (int i = 0; i < 50; i++) {
        double speed = i < 25 ? 4.0 : 0.0;
        one.setHolonomicDriveTarget(speed, 0.0, 1.0);
        two.setHolonomicDriveTarget(speed, 0.0, 1.0);
        var a = one.stepRobotPeriod().robotPoseBlueOrigin();
        var b = two.stepRobotPeriod().robotPoseBlueOrigin();
        assertEquals(a.xMeters(), b.xMeters(), 0.01);
        assertEquals(a.yMeters(), b.yMeters(), 0.01);
        largestDifference = Math.max(largestDifference, Math.abs(a.qy() - b.qy()));
        largestPitch = Math.max(largestPitch, Math.abs(a.qy()));
      }
      assertTrue(largestPitch > 1e-4, "pitch " + largestPitch);
      assertEquals(0.0, largestDifference, 0.3 * largestPitch);
    }
  }

  @Test
  void aTopHeavyRobotTipsAndALowOneDoesNot() {
    double[] lowestUp = {1.0, 1.0};
    double[] weightHeights = {0.15, 1.8};
    for (int k = 0; k < 2; k++) {
      try (YapsWorld world = open(weighted(true, weightHeights[k]))) {
        world.setHolonomicDriveTarget(4.0, 0.0, 0.0);
        for (int i = 0; i < 75; i++) {
          var p = world.stepRobotPeriod().robotPoseBlueOrigin();
          double up = 1.0 - 2.0 * (p.qx() * p.qx() + p.qy() * p.qy());
          lowestUp[k] = Math.min(lowestUp[k], up);
        }
      }
    }
    assertTrue(lowestUp[0] > 0.999, "low robot " + lowestUp[0]);
    assertTrue(lowestUp[1] < 0.9, "top-heavy robot " + lowestUp[1]);
  }

  @Test
  void originHeightChangesOnlyWhereThePoseIsMeasured() {
    RobotModel raised =
        RobotModel.fromMjcfString(robotXml(0.3, ""), folder, "robot").withOriginHeightMeters(0.3);
    try (YapsWorld onFloor = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"));
        YapsWorld above = open(raised)) {
      onFloor.setHolonomicDriveTarget(1.5, 0.0, 0.0);
      above.setHolonomicDriveTarget(1.5, 0.0, 0.0);
      YapsWorldSnapshot a = step(onFloor, 50);
      YapsWorldSnapshot b = step(above, 50);
      assertEquals(0.0, a.robotOriginHeightMeters());
      assertEquals(0.3, b.robotOriginHeightMeters());
      assertEquals(
          a.robotPoseBlueOrigin().zMeters() + 0.3, b.robotPoseBlueOrigin().zMeters(), 0.005);
      assertEquals(a.robotPoseBlueOrigin().xMeters(), b.robotPoseBlueOrigin().xMeters(), 0.05);
    }
  }

  @Test
  void robotWithMoreMotorsThanTheDefaultCapacityWorks() {
    StringBuilder more = new StringBuilder();
    for (int i = 0; i < 40; i++) {
      more.append("<motor name=\"spare_%d\" joint=\"j_wrist\" gear=\"0.001\"/>".formatted(i));
    }
    try (YapsWorld world =
        open(RobotModel.fromMjcfString(robotXml(0.0, more.toString()), folder, "robot"))) {
      for (String motor : world.motorNames()) {
        world.setMotorCommand(motor, 0.2);
      }
      step(world, 50);
      assertEquals(0.2, world.jointPosition("j_elevator"), 0.02);
    }
  }

  private static void assertPose(final TelemetryPose expected, final TelemetryPose actual) {
    double[] e = expected.toDoubleArray();
    double[] a = actual.toDoubleArray();
    // q and -q are the same rotation.
    double sign = Math.signum(e[3] * a[3] + e[4] * a[4] + e[5] * a[5] + e[6] * a[6]);
    for (int i = 0; i < e.length; i++) {
      assertEquals(e[i], i < 3 ? a[i] : sign * a[i], 1e-6, "value " + i + " of " + actual);
    }
  }

  /** The joints alone decide where the components are, however the robot moves on the field. */
  @Test
  void componentPosesFollowTheJointsInTheRobotFrame() {
    try (YapsWorld world = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
      assertEquals(List.of("carriage", "wrist"), world.componentBodyNames());
      world.setMotorCommand("elevator", 0.5);
      world.setMotorCommand("wrist", 1.0);
      world.setHolonomicDriveTarget(1.5, 0.5, 2.0);
      for (int i = 0; i < 50; i++) {
        var poses = world.stepRobotPeriod().robotComponentPoses();
        double height = 0.25 + world.jointPosition("j_elevator");
        double halfAngle = 0.5 * world.jointPosition("j_wrist");
        assertEquals(2, poses.size());
        assertPose(new TelemetryPose(0, 0, height, 1, 0, 0, 0), poses.get(0));
        assertPose(
            new TelemetryPose(0.2, 0, height, Math.cos(halfAngle), 0, Math.sin(halfAngle), 0),
            poses.get(1));
      }
      assertTrue(world.jointPosition("j_elevator") > 0.4);
    }
  }

  @Test
  void componentPosesAreReadyBeforeTheFirstStepAndSurviveMovingTheRobot() {
    try (YapsWorld world = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
      var before = world.snapshot().robotComponentPoses();
      assertPose(new TelemetryPose(0.2, 0, 0.25, 1, 0, 0, 0), before.get(1));
      world.setRobotPose(9.0, 3.0, 2.0);
      var moved = world.snapshot().robotComponentPoses();
      assertPose(before.get(0), moved.get(0));
      assertPose(before.get(1), moved.get(1));
    }
  }

  @Test
  void componentsCanBeChosenAndReordered() {
    RobotModel robot = RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot");
    try (YapsWorld world =
        open(robot.withComponentBodies("wrist", "carriage").withOriginHeightMeters(0.0))) {
      assertEquals(List.of("wrist", "carriage"), world.componentBodyNames());
      var poses = step(world, 1).robotComponentPoses();
      assertEquals(0.2, poses.get(0).xMeters(), 1e-6);
      assertEquals(0.0, poses.get(1).xMeters(), 1e-6);
    }
    try (YapsWorld world = open(robot.withComponentBodies("wrist"))) {
      assertEquals(1, step(world, 1).robotComponentPoses().size());
    }
    String typo =
        messageOf(IllegalArgumentException.class, () -> open(robot.withComponentBodies("wrst")));
    assertTrue(typo.contains("wrst") && typo.contains("[carriage, wrist]"), typo);
  }

  /** Leaving a body out would give all later components the pose of their neighbor. */
  @Test
  void bodiesWithoutNameOrJointKeepTheirPlaceInTheOrder() {
    RobotModel robot =
        RobotModel.fromMjcfString(
            """
            <mujoco><worldbody><body name="robot"><freejoint/>
              <geom type="box" size="0.3 0.3 0.05" pos="0 0 0.15" mass="40"/>
              <body name="a" pos="0.1 0 0.3"><joint name="j_a" axis="0 0 1"/>
                <geom size="0.02" mass="1"/>
                <body name="a_child" pos="0.1 0 0"><geom size="0.02" mass="1"/></body>
              </body>
              <body pos="0.3 0 0.3"><geom size="0.02" mass="1"/></body>
              <body name="b" pos="0.4 0 0.3"><geom size="0.02" mass="1"/></body>
            </body></worldbody></mujoco>
            """,
            null,
            "robot");
    try (YapsWorld world = open(robot)) {
      assertEquals(List.of("a", "a_child", "", "b"), world.componentBodyNames());
      var poses = step(world, 1).robotComponentPoses();
      for (int i = 0; i < 4; i++) {
        assertEquals(0.1 * (i + 1), poses.get(i).xMeters(), 1e-6);
      }
      assertTrue(world.flexingFieldPanelPosesBlueOrigin().isEmpty());
    }
  }

  private static String messageOf(final Class<? extends Exception> type, final Executable mistake) {
    return String.valueOf(assertThrows(type, mistake).getMessage());
  }

  @Test
  void mistakesNameWhatIsWrong() {
    try (YapsWorld world = open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "robot"))) {
      String typo =
          messageOf(IllegalArgumentException.class, () -> world.setMotorCommand("elevatr", 0.0));
      assertTrue(typo.contains("elevatr") && typo.contains("[elevator, wrist]"), typo);
      assertThrows(IllegalArgumentException.class, () -> world.jointPosition("elevator"));
      assertThrows(
          IllegalArgumentException.class, () -> world.setMotorCommand("elevator", Double.NaN));
    }
    String noMesh =
        messageOf(
            IllegalStateException.class,
            () -> open(RobotModel.fromMjcfString(robotXml(0.0, ""), null, "robot")));
    assertTrue(noMesh.contains("claw.obj"), noMesh);
    String noBody =
        messageOf(
            IllegalStateException.class,
            () -> open(RobotModel.fromMjcf(folder.resolve("robot.xml"), "chassis")));
    assertTrue(noBody.contains("chassis"), noBody);
    assertThrows(
        UncheckedIOException.class,
        () -> RobotModel.fromMjcf(folder.resolve("missing.xml"), "robot"));
  }

  @Test
  void builtInChassisHasNoNamedMotors() {
    try (YapsWorld world = YapsWorld.create(config(50.0), nativeLibrary)) {
      assertTrue(world.motorNames().isEmpty());
      assertTrue(world.componentBodyNames().isEmpty());
      assertTrue(step(world, 1).robotComponentPoses().isEmpty());
      assertEquals(YapsWorld.BUILT_IN_ORIGIN_HEIGHT_METERS, world.robotOriginHeightMeters());
      assertThrows(IllegalArgumentException.class, () -> world.setMotorCommand("elevator", 0.0));
    }
  }
}
