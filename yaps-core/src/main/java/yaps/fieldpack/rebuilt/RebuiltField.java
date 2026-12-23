// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.fieldpack.rebuilt;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import java.util.List;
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

  /** Distance between the two alliance walls. The welded AprilTag layout of WPILib has 16.541 m. */
  public static final Distance FIELD_LENGTH = Meters.of(16.54);

  /** Distance between the two side walls. The welded AprilTag layout of WPILib has 8.069 m. */
  public static final Distance FIELD_WIDTH = Meters.of(8.07);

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

  private RebuiltField() {}

  /**
   * Creates the bending walls, four Bumps, two Hub funnels and the nets behind them.
   *
   * @return field parts of the 16.54 m by 8.07 m field, without the Towers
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
   * Returns the Tower of each alliance as a solid box.
   *
   * <p>The field pack already contains them. Pass them to {@code SimWorldConfig.withObstacles(...)}
   * only if you use {@link #createConfig()} without {@code withSeasonField("rebuilt")}.
   *
   * @return blue Tower, then red Tower
   */
  public static List<FieldObstacle> defaultObstacles() {
    return List.of(tower("blue_alliance_tower", 1.175), tower("red_alliance_tower", 15.365));
  }

  private static FieldRamp bump(final String name, final double centerX, final double centerY) {
    return new FieldRamp(
        name, centerX, centerY, 1.12, 1.85, 0.165, FieldMaterialPreset.PLYWOOD_BUMP);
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

  private static FieldObstacle tower(final String name, final double centerX) {
    return FieldObstacle.standingOnCarpet(name, centerX, 0.5 * WIDTH_METERS, 0.275, 0.485, 1.98);
  }
}
