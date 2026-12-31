// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import java.io.StringReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HexFormat;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import javax.xml.parsers.DocumentBuilderFactory;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.w3c.dom.Element;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.xml.sax.InputSource;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.RobotModel;
import yaps.fieldpack.rebuilt.ClimbDetail;
import yaps.fieldpack.rebuilt.RebuiltField;
import yaps.fieldpack.rebuilt.RebuiltSeasonFieldProvider;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/** Covers the size and place of the 2026 Towers, and what robots and balls can do at them. */
final class RebuiltTowerClimbDetailTest {

  private static final double LENGTH = 16.54048;
  private static final double WIDTH = 8.06958;
  private static final double REACH = 1.14;
  private static final double INCH = 0.0254;
  private static final double RUNG_X = 41.755 * INCH;
  private static final double RUNG_RADIUS = 0.83 * INCH;
  private static final double LOW_RUNG_Z = 27.0 * INCH;

  /** Middle of each Tower along its wall, as in the YACS field export. */
  private static final double BLUE_Y = 0.5 * WIDTH - 11.375 * INCH;

  private static final double RED_Y = 0.5 * WIDTH + 11.375 * INCH;

  /** The MJCF text has 5 decimals. */
  private static final double ROUNDING = 1.0e-5;

  /** A part of a Tower as the space it fills, with X, Y and Z in this order. */
  private record Part(String type, List<Double> min, List<Double> max, Element geom) {}

  private static double[] numbers(final Element geom, final String attribute) {
    return Arrays.stream(geom.getAttribute(attribute).split(" "))
        .mapToDouble(Double::parseDouble)
        .toArray();
  }

  private static Map<String, Part> detailedParts() throws Exception {
    String mjcf = RebuiltField.towerMjcf(ClimbDetail.HIGH_FIDELITY);
    Element root =
        DocumentBuilderFactory.newInstance()
            .newDocumentBuilder()
            .parse(new InputSource(new StringReader("<worldbody>" + mjcf + "</worldbody>")))
            .getDocumentElement();
    Map<String, Part> parts = new LinkedHashMap<>();
    var geoms = root.getElementsByTagName("geom");
    assertEquals(root.getChildNodes().getLength(), geoms.getLength(), "only geoms");
    for (int i = 0; i < geoms.getLength(); i++) {
      Element geom = (Element) geoms.item(i);
      double[] size = numbers(geom, "size");
      double[] min = new double[3];
      double[] max = new double[3];
      String type = geom.getAttribute("type");
      if (type.equals("cylinder")) {
        double[] ends = numbers(geom, "fromto");
        assertEquals(ends[0], ends[3], "the rung runs along Y");
        assertEquals(ends[2], ends[5], "the rung is level");
        for (int axis = 0; axis < 3; axis++) {
          double radius = axis == 1 ? 0.0 : size[0];
          min[axis] = ends[axis] - radius;
          max[axis] = ends[axis + 3] + radius;
        }
      } else {
        double[] center = numbers(geom, "pos");
        for (int axis = 0; axis < 3; axis++) {
          min[axis] = center[axis] - size[axis];
          max[axis] = center[axis] + size[axis];
        }
      }
      Part before =
          parts.put(geom.getAttribute("name"), new Part(type, boxed(min), boxed(max), geom));
      assertEquals(null, before, "names are unique");
    }
    return parts;
  }

  private static List<Double> boxed(final double[] values) {
    return Arrays.stream(values).boxed().toList();
  }

  private static Part part(final Map<String, Part> parts, final String name) {
    return Objects.requireNonNull(parts.get(name), name);
  }

  // Size and place

  @Test
  void fieldHasTheExactSizeOfTheGameManual() {
    assertEquals(16.540480, RebuiltField.FIELD_LENGTH.in(Meters), 1.0e-12);
    assertEquals(8.069580, RebuiltField.FIELD_WIDTH.in(Meters), 1.0e-12);
    assertEquals(651.2 * INCH, RebuiltField.FIELD_LENGTH.in(Meters), 1.0e-12);
    assertEquals(317.7 * INCH, RebuiltField.FIELD_WIDTH.in(Meters), 1.0e-12);
    for (ClimbDetail detail : ClimbDetail.values()) {
      var pack = new RebuiltSeasonFieldProvider(detail);
      assertEquals(LENGTH, pack.manifest().fieldLengthMeters());
      assertEquals(WIDTH, pack.manifest().fieldWidthMeters());
      assertEquals(LENGTH, pack.arenaField().fieldLengthMeters());
      assertEquals(WIDTH, pack.arenaField().fieldWidthMeters());
    }
  }

  @Test
  void boxesReachFromTheWallsToTheYaeceDistance() {
    List<FieldObstacle> boxes = RebuiltField.towerObstacles(ClimbDetail.FAST_BOUNDING_BOX);
    assertEquals(RebuiltField.defaultObstacles(), boxes);
    assertEquals(
        List.of("blue_alliance_tower", "red_alliance_tower"),
        boxes.stream().map(FieldObstacle::name).toList());
    double[][] endsX = {{0.0, REACH}, {LENGTH - REACH, LENGTH}};
    for (int i = 0; i < 2; i++) {
      FieldObstacle box = boxes.get(i);
      assertEquals(endsX[i][0], box.centerXMeters() - box.halfExtentXMeters(), 1.0e-12);
      assertEquals(endsX[i][1], box.centerXMeters() + box.halfExtentXMeters(), 1.0e-12);
      assertEquals(i == 0 ? 3.746 : 4.324, box.centerYMeters(), 0.0005);
      assertEquals(1.25, 2.0 * box.halfExtentYMeters(), 1.0e-12);
      assertEquals(0.0, box.centerZMeters() - box.halfExtentZMeters(), 1.0e-12);
      assertEquals(1.988, box.centerZMeters() + box.halfExtentZMeters(), 1.0e-12);
    }
  }

  @Test
  void towersStandAtTheirAprilTagsAndMirrorEachOther() {
    List<FieldObstacle> boxes = RebuiltField.defaultObstacles();
    FieldObstacle blue = boxes.get(0);
    FieldObstacle red = boxes.get(1);
    // Tags 31 and 15 in 2026-rebuilt-welded.csv of WPILib, in inches from the middle of the field.
    assertEquals(0.5 * WIDTH - 11.369582677165 * INCH, blue.centerYMeters(), 0.0002);
    assertEquals(0.5 * WIDTH + 11.380417322835 * INCH, red.centerYMeters(), 0.0002);
    // Half a turn around the middle of the field puts one Tower onto the other.
    assertEquals(LENGTH, blue.centerXMeters() + red.centerXMeters(), 1.0e-12);
    assertEquals(WIDTH, blue.centerYMeters() + red.centerYMeters(), 1.0e-12);
  }

  /** The digest is a constant, so it goes stale when somebody moves a box. */
  @ParameterizedTest
  @EnumSource(ClimbDetail.class)
  void digestIsTheOneOfFieldBaker(final ClimbDetail detail) throws Exception {
    SeasonFieldManifest manifest = new RebuiltSeasonFieldProvider(detail).manifest();
    // The same bytes as encode_colbin(...) in tools/field-baker.
    ByteBuffer file = ByteBuffer.allocate(1024).order(ByteOrder.LITTLE_ENDIAN);
    file.put("YAPSCOL\0".getBytes(StandardCharsets.UTF_8)).putInt(manifest.obstacles().size());
    manifest.obstacles().stream()
        .sorted(Comparator.comparing(FieldObstacle::name))
        .forEach(
            box -> {
              byte[] name = box.name().getBytes(StandardCharsets.UTF_8);
              file.putShort((short) name.length).put(name);
              file.putDouble(box.centerXMeters())
                  .putDouble(box.centerYMeters())
                  .putDouble(box.centerZMeters())
                  .putDouble(box.halfExtentXMeters())
                  .putDouble(box.halfExtentYMeters())
                  .putDouble(box.halfExtentZMeters());
            });
    byte[] written = Arrays.copyOf(file.array(), file.position());
    assertEquals(
        HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(written)),
        manifest.collisionAssetDigest());
  }

  @Test
  void rungsAreSteelPipesAtTheOfficialHeights() throws Exception {
    Map<String, Part> parts = detailedParts();
    assertEquals(18, parts.size());
    Map<String, Double> heights = Map.of("low", 27.0, "mid", 45.0, "high", 63.0);
    for (String tower : List.of("blue_tower", "red_tower")) {
      double x = tower.startsWith("blue") ? RUNG_X : LENGTH - RUNG_X;
      double y = tower.startsWith("blue") ? BLUE_Y : RED_Y;
      heights.forEach(
          (name, inches) -> {
            Part rung = part(parts, tower + "_" + name + "_rung");
            assertEquals("cylinder", rung.type());
            assertEquals(1.66 * INCH, rung.max().get(2) - rung.min().get(2), ROUNDING);
            assertEquals(47.0 * INCH, rung.max().get(1) - rung.min().get(1), 2.0 * ROUNDING);
            assertEquals(x, 0.5 * (rung.min().get(0) + rung.max().get(0)), ROUNDING);
            assertEquals(y, 0.5 * (rung.min().get(1) + rung.max().get(1)), ROUNDING);
            assertEquals(inches * INCH, 0.5 * (rung.min().get(2) + rung.max().get(2)), ROUNDING);
          });
      Part south = part(parts, tower + "_upright_south");
      Part north = part(parts, tower + "_upright_north");
      assertEquals(32.25 * INCH, north.min().get(1) - south.max().get(1), 3.0 * ROUNDING);
      assertEquals(y, 0.5 * (south.min().get(1) + north.max().get(1)), ROUNDING);
    }
    assertEquals(6, parts.values().stream().filter(p -> p.type().equals("cylinder")).count());
    for (Part part : parts.values()) {
      for (String attribute : List.of("friction", "solref", "solimp")) {
        assertTrue(
            FieldMaterialPreset.STEEL
                .contactAttributes()
                .contains(attribute + "=\"" + part.geom().getAttribute(attribute) + "\""));
      }
    }
  }

  @Test
  void detailedTowersFillTheSameSpaceAsTheBoxes() throws Exception {
    Map<String, Part> parts = detailedParts();
    for (FieldObstacle box : RebuiltField.defaultObstacles()) {
      boolean blue = box.name().startsWith("blue");
      double front = blue ? Double.NEGATIVE_INFINITY : Double.POSITIVE_INFINITY;
      double[] center = {box.centerXMeters(), box.centerYMeters(), box.centerZMeters()};
      double[] half = {box.halfExtentXMeters(), box.halfExtentYMeters(), box.halfExtentZMeters()};
      for (var entry : parts.entrySet()) {
        if (entry.getKey().startsWith("blue") != blue) {
          continue;
        }
        Part part = entry.getValue();
        for (int axis = 0; axis < 3; axis++) {
          String label = entry.getKey() + " axis " + axis;
          assertTrue(part.min().get(axis) >= center[axis] - half[axis] - 2.0 * ROUNDING, label);
          assertTrue(part.max().get(axis) <= center[axis] + half[axis] + 2.0 * ROUNDING, label);
        }
        front = blue ? Math.max(front, part.max().get(0)) : Math.min(front, part.min().get(0));
      }
      assertEquals(blue ? REACH : LENGTH - REACH, front, 2.0 * ROUNDING, box.name());
    }
  }

  // Choosing a preset

  @Test
  void theBoxIsTheDefaultAndNoPresetHasTheTowersTwice() {
    var standard = new RebuiltSeasonFieldProvider();
    var box = new RebuiltSeasonFieldProvider(ClimbDetail.FAST_BOUNDING_BOX);
    var detailed = new RebuiltSeasonFieldProvider(ClimbDetail.HIGH_FIDELITY);
    assertEquals(ClimbDetail.FAST_BOUNDING_BOX, standard.climbDetail());
    assertEquals(ClimbDetail.HIGH_FIDELITY, detailed.climbDetail());
    assertEquals(box.manifest(), standard.manifest());
    assertEquals(2, box.manifest().obstacles().size());
    assertEquals("", box.mjcfFieldFragment());
    assertEquals(List.of(), detailed.manifest().obstacles());
    assertFalse(detailed.mjcfFieldFragment().isEmpty());
    assertEquals(box.arenaField(), detailed.arenaField());
    assertFalse(
        box.manifest().collisionAssetDigest().equals(detailed.manifest().collisionAssetDigest()));
  }

  // In MuJoCo

  private static SimWorld open(
      final RobotSimConfig robot, final ClimbDetail detail, final int balls) {
    return new SimWorld(
        new SimWorldConfig(robot)
            .withFieldOrigin(FieldOrigin.BLUE)
            .withSeasonField(new RebuiltSeasonFieldProvider(detail))
            .withGamePieceCount(balls)
            .withNativeRequired(true),
        NativeLibraryTestSupport.requireMujoco());
  }

  private static void iterate(final SimWorld world, final int periods) {
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  @ParameterizedTest
  @EnumSource(ClimbDetail.class)
  void bothTowersStopARobotAtTheirFront(final ClimbDetail detail) {
    for (boolean blue : new boolean[] {true, false}) {
      try (SimWorld world = open(new RobotSimConfig(), detail, 0)) {
        double front = blue ? REACH : LENGTH - REACH;
        double away = blue ? 1.0 : -1.0;
        // In front of an upright. The gap between the uprights is only 2 cm narrower than the
        // built-in robot, which can squeeze through it.
        double y = (blue ? BLUE_Y : RED_Y) - 16.875 * INCH;
        world.setSimPose(new Pose2d(front + 1.0 * away, y, new Rotation2d()));
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-2.0 * away, 0.0, 0.0));
        iterate(world, 100);
        double gap = away * (world.getSimPose().getX() - front);
        // The bumpers of the built-in robot are 0.42 m from its middle.
        assertTrue(gap > 0.35 && gap < 0.45, detail + " blue=" + blue + " gap=" + gap);
      }
    }
  }

  @ParameterizedTest
  @EnumSource(ClimbDetail.class)
  void aBallFliesBetweenTheRungsButNotThroughTheBox(final ClimbDetail detail) {
    try (SimWorld world = open(new RobotSimConfig(), detail, 1)) {
      world.setSimPose(new Pose2d(8.0, 2.0, new Rotation2d()));
      // Between the middle and the high rung, above the arms.
      double z = 54.0 * INCH;
      world
          .getGamePieces()
          .launch(new Translation3d(1.6, BLUE_Y, z), new Translation3d(-6.0, 0.0, 0.3));
      double nearest = 1.6;
      for (int i = 0; i < 15; i++) {
        world.simIterate();
        nearest =
            Math.min(nearest, world.getGamePieces().getPoses(FieldOrigin.BLUE).getFirst().getX());
      }
      if (detail == ClimbDetail.HIGH_FIDELITY) {
        assertTrue(nearest < RUNG_X - 0.2, "nearest=" + nearest);
      } else {
        assertTrue(nearest > REACH, "nearest=" + nearest);
      }
    }
  }

  @ParameterizedTest
  @EnumSource(ClimbDetail.class)
  void theBendingWallStaysAtRestBehindTheTower(final ClimbDetail detail) {
    try (SimWorld world = open(new RobotSimConfig(), detail, 0)) {
      iterate(world, 100);
      assertEquals(0.0, world.getMaxPerimeterFlex().in(Meters), 1.0e-4);
    }
  }

  /**
   * A robot that fits between the uprights. Its mast rises next to the rung, and a hook on top
   * reaches over it. The middle of the hook is above the center of mass.
   */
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

  private static RobotSimConfig climber() {
    return new RobotSimConfig().withTrackWidth(Meters.of(0.4)).withRobotModel(CLIMBER);
  }

  private static final Pose2d UNDER_THE_RUNG = new Pose2d(RUNG_X, BLUE_Y, new Rotation2d());

  @Test
  void aRobotHangsFromTheLowRung() {
    try (SimWorld world = open(climber(), ClimbDetail.HIGH_FIDELITY, 0)) {
      // Raise the hook in the open, because it has to pass the rung from the side.
      world.getRobot(0).setMotorCommand("mast", 0.25);
      iterate(world, 100);
      world.setSimPose(UNDER_THE_RUNG);
      iterate(world, 25);
      assertEquals(0.0, world.getSimPose3d().getZ(), 0.01, "still on the carpet");

      world.getRobot(0).setMotorCommand("mast", 0.0);
      iterate(world, 150);
      // The hook rests on top of the rung, 0.56 m above the bottom of the lowered robot.
      double hanging = LOW_RUNG_Z + RUNG_RADIUS - 0.56;
      assertEquals(hanging, world.getSimPose3d().getZ(), 0.03);
      double x = world.getSimPose().getX();
      iterate(world, 250);
      assertEquals(hanging, world.getSimPose3d().getZ(), 0.03, "it keeps hanging for 5 s");
      assertEquals(x, world.getSimPose().getX(), 0.02);
    }
  }

  @Test
  void aRobotCannotStandUnderTheRungOfTheBox() {
    try (SimWorld world = open(climber(), ClimbDetail.FAST_BOUNDING_BOX, 0)) {
      String message =
          String.valueOf(
              assertThrows(
                      RobotSimConfigurationException.class, () -> world.setSimPose(UNDER_THE_RUNG))
                  .getMessage());
      assertTrue(message.contains("the obstacle 'blue_alliance_tower'"), message);
    }
  }
}
