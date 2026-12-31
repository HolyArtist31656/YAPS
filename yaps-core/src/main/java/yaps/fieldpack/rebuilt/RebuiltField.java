// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.fieldpack.rebuilt;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import java.util.List;
import java.util.Locale;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.ArenaFieldConfig.BackstopNet;
import yaps.core.field.ArenaFieldConfig.FieldRamp;
import yaps.core.field.ArenaFieldConfig.FunnelBase;
import yaps.core.field.ArenaFieldConfig.PerimeterConfig;
import yaps.core.field.ArenaFieldConfig.ScoringFunnel;
import yaps.core.scene.FieldMaterialPreset;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/**
 * Sizes and field parts of the 2026 game REBUILT.
 *
 * <p>To simulate the whole field, select it by name:
 *
 * <pre>{@code
 * SimWorld world =
 *     new SimWorld(
 *         new SimWorldConfig(robot)
 *             .withSeasonField(RebuiltField.FIELD_ID)
 *             .withGamePieceCount(24));
 * }</pre>
 */
public final class RebuiltField {

  /** Name of this field for {@code SimWorldConfig.withSeasonField(String)}. */
  public static final String FIELD_ID = "rebuilt";

  /** Distance between the two alliance walls: 651.2 in, from section 5.2 of the game manual. */
  public static final Distance FIELD_LENGTH = Meters.of(16.54048);

  /** Distance between the two side walls: 317.7 in, from section 5.2 of the game manual. */
  public static final Distance FIELD_WIDTH = Meters.of(8.06958);

  /**
   * Distance from an alliance wall to the front of its Tower, the same as in the 2026 season file
   * of YAECE. The game manual has 45.0 in, which is 1.143 m.
   */
  public static final Distance TOWER_REACH = Meters.of(1.14);

  /** Radius of a FUEL ball. */
  public static final Distance FUEL_RADIUS = Meters.of(0.075);

  /** Nominal mass of a FUEL ball. */
  public static final Mass FUEL_MASS = Kilograms.of(0.2155);

  private static final double LENGTH_METERS = FIELD_LENGTH.in(Meters);
  private static final double WIDTH_METERS = FIELD_WIDTH.in(Meters);

  /** Distance from an alliance wall to the middle of its Hub and Bumps. */
  private static final double HUB_FROM_WALL_METERS = 4.62;

  private static final double SOUTH_BUMP_Y_METERS = 2.38;
  private static final double NORTH_BUMP_Y_METERS = 5.69;
  private static final double HUB_RIM_HEIGHT_METERS = 1.83;
  private static final double HUB_TOP_RADIUS_METERS = 0.54;

  // Box around a Tower, as in the 2026 season file of YAECE.
  private static final double TOWER_BOX_WIDTH_METERS = 1.25;
  private static final double TOWER_BOX_HEIGHT_METERS = 1.988;

  // The Towers stand at AprilTags 31 (blue) and 15 (red). FIRST's tag table puts these 11.37 in and
  // 11.38 in from the middle of the wall. The value between them keeps the field symmetric.
  private static final double TOWER_FROM_MIDDLE_METERS = inches(11.375);
  private static final double BLUE_TOWER_Y_METERS = 0.5 * WIDTH_METERS - TOWER_FROM_MIDDLE_METERS;
  private static final double RED_TOWER_Y_METERS = 0.5 * WIDTH_METERS + TOWER_FROM_MIDDLE_METERS;

  // Tower parts, from drawing GE-26500 of the official field drawings. The rungs run along Y
  // through the middle of the uprights: 40 in from the wall, and half of the 3.51 in deep upright.
  private static final double RUNG_FROM_WALL_METERS = inches(40.0 + 0.5 * 3.51);
  private static final double RUNG_RADIUS_METERS = inches(0.5 * 1.66);
  private static final double RUNG_HALF_LENGTH_METERS = inches(0.5 * 47.0);
  private static final double LOW_RUNG_HEIGHT_METERS = inches(27.0);
  private static final double MID_RUNG_HEIGHT_METERS = inches(45.0);
  private static final double HIGH_RUNG_HEIGHT_METERS = inches(63.0);
  private static final double UPRIGHT_HALF_DEPTH_METERS = inches(0.5 * 3.51);
  private static final double UPRIGHT_HALF_WIDTH_METERS = inches(0.5 * 1.5);
  private static final double UPRIGHT_HEIGHT_METERS = inches(72.125);
  private static final double UPRIGHT_FROM_MIDDLE_METERS = inches(0.5 * (32.25 + 1.5));
  private static final double ARM_CENTER_HEIGHT_METERS = inches(35.125 + 0.5 * 1.75);
  private static final double ARM_HALF_HEIGHT_METERS = inches(0.5 * 1.75);

  // The drawing has no numbers for these two. They were read off its scale.
  private static final double FOOT_HALF_WIDTH_METERS = 0.045;
  private static final double FOOT_HEIGHT_METERS = 0.04;

  private RebuiltField() {}

  private static double inches(final double value) {
    return 0.0254 * value;
  }

  /**
   * Creates the bending walls, four Bumps, two Hub funnels and the nets behind them.
   *
   * @return field parts between the walls, without the Towers
   */
  public static ArenaFieldConfig createConfig() {
    double redHubX = LENGTH_METERS - HUB_FROM_WALL_METERS;
    return new ArenaFieldConfig(
        LENGTH_METERS,
        WIDTH_METERS,
        new PerimeterConfig(
            2.13, 0.51, 45_000.0, 2_400.0, 0.035, FieldMaterialPreset.POLYCARBONATE),
        List.of(
            bump("blue_south_bump", HUB_FROM_WALL_METERS, SOUTH_BUMP_Y_METERS),
            bump("blue_north_bump", HUB_FROM_WALL_METERS, NORTH_BUMP_Y_METERS),
            bump("red_south_bump", redHubX, SOUTH_BUMP_Y_METERS),
            bump("red_north_bump", redHubX, NORTH_BUMP_Y_METERS)),
        // Game pieces that miss roll off the Hub toward the middle of the field.
        List.of(
            hub("blue_hub_funnel", AllianceColor.BLUE, HUB_FROM_WALL_METERS, 12.0),
            hub("red_hub_funnel", AllianceColor.RED, redHubX, -12.0)),
        List.of(
            net("blue_hub_funnel_net", HUB_FROM_WALL_METERS + HUB_TOP_RADIUS_METERS + 0.06),
            net("red_hub_funnel_net", redHubX - HUB_TOP_RADIUS_METERS - 0.06)));
  }

  /**
   * Returns the Tower of each alliance as a solid box, 1.14 m deep, 1.25 m wide and 1.988 m high.
   *
   * <p>The field pack already contains them. Pass them to {@code SimWorldConfig.withObstacles(...)}
   * only if you use {@link #createConfig()} without {@code withSeasonField("rebuilt")}.
   *
   * <p>As on the real field, each Tower is 0.29 m to the right of the middle of its wall, seen from
   * behind the wall. The blue one is centered at y = 3.746 m (AprilTag 31), the red one at y =
   * 4.324 m (AprilTag 15).
   *
   * @return blue Tower, then red Tower
   */
  public static List<FieldObstacle> defaultObstacles() {
    double fromWall = 0.5 * TOWER_REACH.in(Meters);
    return List.of(
        towerBox("blue_alliance_tower", fromWall, BLUE_TOWER_Y_METERS),
        towerBox("red_alliance_tower", LENGTH_METERS - fromWall, RED_TOWER_Y_METERS));
  }

  /**
   * Returns the solid boxes that stand for the Towers at a level of detail.
   *
   * @param detail shape of the Towers
   * @return {@link #defaultObstacles()}, or an empty list for {@link ClimbDetail#HIGH_FIDELITY},
   *     whose parts are in {@link #towerMjcf(ClimbDetail)}
   */
  public static List<FieldObstacle> towerObstacles(final ClimbDetail detail) {
    return switch (detail) {
      case FAST_BOUNDING_BOX -> defaultObstacles();
      case HIGH_FIDELITY -> List.of();
    };
  }

  /**
   * Returns the parts of both Towers as MJCF geoms, measured from the blue origin.
   *
   * <p>Each Tower has three rungs, two uprights with a foot, and an arm from each upright to the
   * alliance wall. All parts are {@link FieldMaterialPreset#STEEL}. The names are {@code
   * blue_tower_low_rung}, {@code blue_tower_mid_rung}, {@code blue_tower_high_rung} and so on, and
   * the same with {@code red}. The thin plate on the floor, the diagonal braces and the corner
   * plates are left out. The width of the arms is a guess.
   *
   * @param detail shape of the Towers
   * @return MJCF elements for the world body, or an empty string for {@link
   *     ClimbDetail#FAST_BOUNDING_BOX}, whose boxes are in {@link #towerObstacles(ClimbDetail)}
   */
  public static String towerMjcf(final ClimbDetail detail) {
    return switch (detail) {
      case FAST_BOUNDING_BOX -> "";
      case HIGH_FIDELITY ->
          towerParts("blue_tower", 0.0, 1.0, BLUE_TOWER_Y_METERS)
              + towerParts("red_tower", LENGTH_METERS, -1.0, RED_TOWER_Y_METERS);
    };
  }

  /** Writes one Tower. {@code intoField} is the X direction from its wall into the field. */
  private static String towerParts(
      final String name, final double wallX, final double intoField, final double middleY) {
    double rungX = wallX + intoField * RUNG_FROM_WALL_METERS;
    StringBuilder xml = new StringBuilder(4096);
    appendRung(xml, name + "_low_rung", rungX, middleY, LOW_RUNG_HEIGHT_METERS);
    appendRung(xml, name + "_mid_rung", rungX, middleY, MID_RUNG_HEIGHT_METERS);
    appendRung(xml, name + "_high_rung", rungX, middleY, HIGH_RUNG_HEIGHT_METERS);
    double armLength = RUNG_FROM_WALL_METERS - UPRIGHT_HALF_DEPTH_METERS;
    for (int side = -1; side <= 1; side += 2) {
      String suffix = side < 0 ? "_south" : "_north";
      double y = middleY + side * UPRIGHT_FROM_MIDDLE_METERS;
      appendBox(
          xml,
          name + "_upright" + suffix,
          new double[] {rungX, y, 0.5 * UPRIGHT_HEIGHT_METERS},
          new double[] {
            UPRIGHT_HALF_DEPTH_METERS, UPRIGHT_HALF_WIDTH_METERS, 0.5 * UPRIGHT_HEIGHT_METERS
          });
      appendBox(
          xml,
          name + "_foot" + suffix,
          new double[] {rungX, y, 0.5 * FOOT_HEIGHT_METERS},
          new double[] {
            TOWER_REACH.in(Meters) - RUNG_FROM_WALL_METERS,
            FOOT_HALF_WIDTH_METERS,
            0.5 * FOOT_HEIGHT_METERS
          });
      appendBox(
          xml,
          name + "_arm" + suffix,
          new double[] {wallX + intoField * 0.5 * armLength, y, ARM_CENTER_HEIGHT_METERS},
          new double[] {0.5 * armLength, UPRIGHT_HALF_WIDTH_METERS, ARM_HALF_HEIGHT_METERS});
    }
    return xml.toString();
  }

  private static void appendRung(
      final StringBuilder xml,
      final String name,
      final double x,
      final double middleY,
      final double z) {
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"%s\" type=\"cylinder\" fromto=\"%.5f %.5f %.5f %.5f %.5f %.5f\""
                + " size=\"%.6f\" %s/>",
            name,
            x,
            middleY - RUNG_HALF_LENGTH_METERS,
            z,
            x,
            middleY + RUNG_HALF_LENGTH_METERS,
            z,
            RUNG_RADIUS_METERS,
            FieldMaterialPreset.STEEL.contactAttributes()));
  }

  private static void appendBox(
      final StringBuilder xml, final String name, final double[] center, final double[] half) {
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"%s\" type=\"box\" pos=\"%.5f %.5f %.5f\" size=\"%.5f %.5f %.5f\" %s/>",
            name,
            center[0],
            center[1],
            center[2],
            half[0],
            half[1],
            half[2],
            FieldMaterialPreset.STEEL.contactAttributes()));
  }

  private static FieldRamp bump(final String name, final double centerX, final double centerY) {
    return new FieldRamp(name, centerX, centerY, 1.12, 1.85, 0.165, FieldMaterialPreset.HDPE);
  }

  private static ScoringFunnel hub(
      final String name,
      final AllianceColor alliance,
      final double centerX,
      final double deckTiltDegrees) {
    return new ScoringFunnel(
        name,
        alliance,
        centerX,
        0.5 * WIDTH_METERS,
        HUB_RIM_HEIGHT_METERS,
        1.25,
        HUB_TOP_RADIUS_METERS,
        0.28,
        35.0,
        1.8,
        FieldMaterialPreset.POLYCARBONATE,
        new FunnelBase(1.16, 1.08, deckTiltDegrees));
  }

  private static BackstopNet net(final String name, final double centerX) {
    return new BackstopNet(
        name,
        centerX,
        0.5 * WIDTH_METERS,
        HUB_RIM_HEIGHT_METERS + 0.52,
        1.24,
        1.04,
        12.0,
        1.2,
        FieldMaterialPreset.NETTING);
  }

  private static FieldObstacle towerBox(
      final String name, final double centerX, final double centerY) {
    return FieldObstacle.standingOnCarpet(
        name,
        centerX,
        centerY,
        0.5 * TOWER_REACH.in(Meters),
        0.5 * TOWER_BOX_WIDTH_METERS,
        TOWER_BOX_HEIGHT_METERS);
  }
}
