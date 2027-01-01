// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import java.io.StringReader;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;
import javax.xml.parsers.DocumentBuilderFactory;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.w3c.dom.Element;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.xml.sax.InputSource;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.field.FieldPartMjcf;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.RobotModel;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/** Covers the text of the ready-made field parts, and what robots can do with them in MuJoCo. */
final class FieldPartMjcfTest {

  private static final FieldMaterialPreset STEEL = FieldMaterialPreset.STEEL;
  private static final FieldMaterialPreset HDPE = FieldMaterialPreset.HDPE;
  private static final Translation3d ZERO = new Translation3d();
  private static final Translation3d UP = new Translation3d(0.0, 0.0, 1.0);

  /** The low rung of a 2026 Tower, across the middle of the field. */
  private static final double BAR_X = 8.0;

  private static final double BAR_Z = 0.686;
  private static final double BAR_DIAMETER = 0.0422;

  private static final String BAR =
      FieldPartMjcf.bar(
          "bar",
          new Translation3d(BAR_X, 3.4, BAR_Z),
          new Translation3d(BAR_X, 4.6, BAR_Z),
          BAR_DIAMETER,
          STEEL);

  private static final double DOOR_X = 8.0;

  private static String panel(final double massKg) {
    return FieldPartMjcf.box(
        "door_panel", new Translation3d(0.0, 0.5, 0.0), 0.04, 1.0, 1.0, massKg, HDPE);
  }

  private static String door(
      final double minDegrees, final double maxDegrees, final double spring) {
    return FieldPartMjcf.hinged(
        "door",
        new Translation3d(DOOR_X, 3.5, 0.6),
        UP,
        minDegrees,
        maxDegrees,
        spring,
        4.0,
        panel(5.0));
  }

  private static Element parse(final String mjcf) throws Exception {
    return DocumentBuilderFactory.newInstance()
        .newDocumentBuilder()
        .parse(new InputSource(new StringReader("<worldbody>" + mjcf + "</worldbody>")))
        .getDocumentElement();
  }

  private static Element only(final Element parent, final String tag) {
    assertEquals(1, parent.getElementsByTagName(tag).getLength(), tag);
    return (Element) parent.getElementsByTagName(tag).item(0);
  }

  private static void assertNumbers(
      final Element element, final String attribute, final double... expected) {
    double[] actual =
        Arrays.stream(element.getAttribute(attribute).split(" "))
            .mapToDouble(Double::parseDouble)
            .toArray();
    assertArrayEquals(expected, actual, 1.0e-5, attribute);
  }

  // The text

  @Test
  void barHasItsTwoEndsAndHalfItsThickness() throws Exception {
    Element geom = only(parse(BAR), "geom");
    assertEquals("bar", geom.getAttribute("name"));
    assertEquals("capsule", geom.getAttribute("type"));
    assertNumbers(geom, "fromto", BAR_X, 3.4, BAR_Z, BAR_X, 4.6, BAR_Z);
    assertNumbers(geom, "size", 0.0211);
    assertTrue(BAR.contains(STEEL.contactAttributes()), BAR);
    assertEquals("", geom.getAttribute("mass"));
  }

  @Test
  void boxHasItsCenterAndHalfItsSizes() throws Exception {
    Element geom =
        only(
            parse(FieldPartMjcf.box("post", new Translation3d(1, 2, 0.6), 0.1, 0.2, 1.2, HDPE)),
            "geom");
    assertEquals("box", geom.getAttribute("type"));
    assertNumbers(geom, "pos", 1.0, 2.0, 0.6);
    assertNumbers(geom, "size", 0.05, 0.1, 0.6);
  }

  @Test
  void hingedHoldsItsShapesAndTurnsAroundAUnitAxis() throws Exception {
    String text =
        FieldPartMjcf.hinged(
            "flap",
            new Translation3d(4.0, 2.0, 1.5),
            new Translation3d(0.0, 1.0e-3, 0.0),
            -30.0,
            90.0,
            0.0,
            0.5,
            FieldPartMjcf.bar("flap_bar", ZERO, new Translation3d(0, 0, -0.5), 0.03, 2.5, STEEL));
    Element body = only(parse(text), "body");
    Element joint = only(body, "joint");
    assertEquals("flap", body.getAttribute("name"));
    assertNumbers(body, "pos", 4.0, 2.0, 1.5);
    assertEquals("hinge", joint.getAttribute("type"));
    assertNumbers(joint, "axis", 0.0, 1.0, 0.0);
    assertNumbers(joint, "range", -30.0, 90.0);
    assertNumbers(joint, "stiffness", 0.0);
    assertNumbers(joint, "damping", 0.5);
    assertNumbers(only(body, "geom"), "mass", 2.5);
  }

  private static Arguments wrong(final String message, final Executable call) {
    return Arguments.of(message, call);
  }

  /** Each value is finite, but the length is not. */
  private static final Translation3d TOO_LONG = new Translation3d(0.0, 1.0e308, 1.7e308);

  private static Stream<Arguments> wrongValues() {
    Translation3d nowhere = new Translation3d(Double.NaN, 0.0, 0.0);
    String massless = FieldPartMjcf.bar("rod", ZERO, UP, 0.03, STEEL);
    return Stream.of(
        wrong("name must not be blank", () -> FieldPartMjcf.bar(" ", ZERO, UP, 0.1, STEEL)),
        wrong("must not contain", () -> FieldPartMjcf.bar("a\"b", ZERO, UP, 0.1, STEEL)),
        wrong("must not contain", () -> FieldPartMjcf.bar("a\nb", ZERO, UP, 0.1, STEEL)),
        wrong("'b': start must be finite", () -> FieldPartMjcf.bar("b", nowhere, UP, 0.1, STEEL)),
        wrong("'b': diameterMeters", () -> FieldPartMjcf.bar("b", ZERO, UP, 0.0, STEEL)),
        wrong("from start to end", () -> FieldPartMjcf.bar("b", UP, UP, 0.1, STEEL)),
        wrong("'b': massKg", () -> FieldPartMjcf.bar("b", ZERO, UP, 0.1, 0.0, STEEL)),
        wrong("'b': massKg", () -> FieldPartMjcf.bar("b", ZERO, UP, 0.1, Double.NaN, STEEL)),
        wrong("lengthXMeters", () -> FieldPartMjcf.box("b", ZERO, -1.0, 1.0, 1.0, HDPE)),
        wrong("widthYMeters", () -> FieldPartMjcf.box("b", ZERO, 1.0, 0.0, 1.0, HDPE)),
        wrong("heightZMeters", () -> FieldPartMjcf.box("b", ZERO, 1.0, 1.0, 1.0e-6, HDPE)),
        wrong("'door': minDegrees", () -> door(10.0, 90.0, 0.0)),
        wrong("'door': minDegrees must be 0 or less", () -> door(Double.NaN, 90.0, 0.0)),
        wrong("maxDegrees 0 or more", () -> door(-90.0, Double.POSITIVE_INFINITY, 0.0)),
        wrong("at least 0.0001 less than maxDegrees", () -> door(0.0, 0.0, 0.0)),
        wrong("at least 0.0001 less than maxDegrees", () -> door(0.0, 1.0e-6, 0.0)),
        wrong("'door': springNmPerRad", () -> door(-90.0, 90.0, -1.0)),
        wrong(
            "'d': axis must not be zero",
            () -> FieldPartMjcf.hinged("d", ZERO, ZERO, -1.0, 1.0, 0.0, 0.0, panel(1.0))),
        wrong(
            "'d': axis must not be zero or too long",
            () -> FieldPartMjcf.hinged("d", ZERO, TOO_LONG, -1.0, 1.0, 0.0, 0.0, panel(1.0))),
        wrong(
            "'d': dampingNmPerRadPerSec",
            () -> FieldPartMjcf.hinged("d", ZERO, UP, -1.0, 1.0, 0.0, -1.0, panel(1.0))),
        wrong(
            "'d': shape 1 is blank",
            () -> FieldPartMjcf.hinged("d", ZERO, UP, -1.0, 1.0, 0.0, 0.0, " ")),
        wrong(
            "'d': a moving part needs at least one shape",
            () -> FieldPartMjcf.hinged("d", ZERO, UP, -1.0, 1.0, 0.0, 0.0)),
        wrong(
            "'d': shape 2 has no mass",
            () -> FieldPartMjcf.hinged("d", ZERO, UP, -1, 1, 0, 0, panel(1.0), massless)));
  }

  @ParameterizedTest
  @MethodSource("wrongValues")
  void wrongValuesNameThePartAndTheValue(final String expected, final Executable call) {
    String message =
        String.valueOf(assertThrows(IllegalArgumentException.class, call).getMessage());
    assertTrue(message.contains(expected), message);
  }

  @Test
  @SuppressWarnings("NullAway") // A team's code may not check for null.
  void missingValuesAreRefused() {
    assertThrows(NullPointerException.class, () -> FieldPartMjcf.bar(null, ZERO, UP, 0.1, STEEL));
    assertThrows(NullPointerException.class, () -> FieldPartMjcf.bar("b", null, UP, 0.1, STEEL));
    assertThrows(NullPointerException.class, () -> FieldPartMjcf.bar("b", ZERO, UP, 0.1, null));
    assertThrows(
        NullPointerException.class,
        () -> FieldPartMjcf.hinged("d", ZERO, UP, -1.0, 1.0, 0.0, 0.0, (String) null));
  }

  // In MuJoCo

  private record Pack(String mjcfFieldFragment) implements SeasonFieldProvider {
    @Override
    public String seasonIdentifier() {
      return "parts";
    }

    @Override
    public SeasonFieldManifest manifest() {
      return new SeasonFieldManifest("parts", "Parts", 16.0, 8.0, 1.1, 0, "none", List.of());
    }
  }

  private static SimWorld open(final RobotSimConfig robot, final String mjcf) {
    return new SimWorld(
        new SimWorldConfig(robot)
            .withFieldOrigin(FieldOrigin.BLUE)
            .withSeasonField(new Pack(mjcf))
            .withNativeRequired(true),
        NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  /** A mast that rises next to the bar, with a hook on top that reaches over it. */
  private static final RobotModel CLIMBER =
      RobotModel.fromMjcfString(
          """
          <mujoco>
            <worldbody>
              <body name="robot">
                <freejoint/>
                <geom type="box" size="0.30 0.25 0.05" pos="0 0 0.10" mass="45"/>
                <body name="mast" pos="0 0 0">
                  <joint name="j_mast" type="slide" axis="0 0 1" range="0 0.5"/>
                  <geom type="box" size="0.01 0.05 0.19" pos="0.06 0 0.39" mass="1"/>
                  <geom type="box" size="0.06 0.05 0.01" pos="0.01 0 0.57" mass="1"/>
                </body>
              </body>
            </worldbody>
            <contact><exclude body1="robot" body2="mast"/></contact>
            <actuator><position name="mast" joint="j_mast" kp="60000" kv="3000"/></actuator>
          </mujoco>
          """,
          null,
          "robot");

  @Test
  void aRobotHangsFromTheBar() {
    RobotSimConfig robot =
        new RobotSimConfig().withTrackWidth(Meters.of(0.4)).withRobotModel(CLIMBER);
    try (SimWorld world = open(robot, BAR)) {
      world.getRobot(0).setMotorCommand("mast", 0.25);
      iterate(world, 100);
      world.setSimPose(new Pose2d(BAR_X, 4.0, new Rotation2d()));
      iterate(world, 25);
      assertEquals(0.0, world.getSimPose3d().getZ(), 0.01, "still on the carpet");

      world.getRobot(0).setMotorCommand("mast", 0.0);
      iterate(world, 400);
      // The hook rests on top of the bar, 0.56 m above the bottom of the lowered robot.
      double hanging = BAR_Z + 0.5 * BAR_DIAMETER - 0.56;
      assertEquals(hanging, world.getSimPose3d().getZ(), 0.03);
    }
  }

  @Test
  void aLowBoxStopsTheRobot() {
    String step = FieldPartMjcf.box("step", new Translation3d(8.0, 4.0, 0.1), 0.2, 2.0, 0.2, HDPE);
    try (SimWorld world = open(new RobotSimConfig(), step)) {
      world.setSimPose(new Pose2d(6.5, 4.0, new Rotation2d()));
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
      iterate(world, 150);
      double gap = 7.9 - world.getSimPose().getX();
      assertTrue(gap > 0.30 && gap < 0.50, "gap=" + gap);
    }
  }

  private static double doorDegrees(final SimWorld world) {
    Pose3d pose = world.getFieldParts().getPose("door", FieldOrigin.BLUE);
    return Math.toDegrees(pose.getRotation().getZ());
  }

  /** Drives through the door for three seconds and returns how far it opened. */
  private static double driveThroughDoor(final SimWorld world) {
    world.setSimPose(new Pose2d(DOOR_X - 1.2, 4.0, new Rotation2d()));
    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.5, 0.0, 0.0));
    double widest = 0.0;
    for (int i = 0; i < 150; i++) {
      world.simIterate();
      widest = Math.max(widest, Math.abs(doorDegrees(world)));
    }
    world.setFieldRelativeChassisSpeeds(new ChassisVelocities());
    return widest;
  }

  @Test
  void aDoorOpensForTheRobotAndItsSpringClosesIt() {
    try (SimWorld world = open(new RobotSimConfig(), door(-90.0, 90.0, 10.0))) {
      assertTrue(world.getFieldParts().getNames().contains("door"));
      double widest = driveThroughDoor(world);
      assertTrue(widest > 45.0 && widest < 95.0, "widest=" + widest);
      assertTrue(world.getSimPose().getX() > DOOR_X + 1.0, "drove through");
      iterate(world, 250);
      assertEquals(0.0, doorDegrees(world), 2.0, "closed again");
    }
  }

  @Test
  void aDoorWithoutASpringStaysOpen() {
    try (SimWorld world = open(new RobotSimConfig(), door(-90.0, 90.0, 0.0))) {
      driveThroughDoor(world);
      iterate(world, 250);
      assertTrue(Math.abs(doorDegrees(world)) > 45.0, "angle=" + doorDegrees(world));
    }
  }

  @Test
  void aDoorThatOnlyOpensTheOtherWayStopsTheRobot() {
    // The robot pushes it toward negative angles.
    try (SimWorld world = open(new RobotSimConfig(), door(0.0, 90.0, 10.0))) {
      double widest = driveThroughDoor(world);
      assertTrue(widest < 10.0, "widest=" + widest);
      assertTrue(world.getSimPose().getX() < DOOR_X, "stopped at the door");
    }
  }
}
