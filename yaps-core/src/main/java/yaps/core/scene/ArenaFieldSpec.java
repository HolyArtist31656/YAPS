// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.List;
import java.util.Objects;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;

/**
 * Physical field geometry and material compliance spec (compliant perimeter walls, driveable Bump
 * ramps, and 6-panel hexagonal flexing polycarbonate Hub funnels) matching YACS {@code
 * yaps-field.json}.
 *
 * @param perimeter compliant perimeter wall spec
 * @param ramps driveable 3D double-ramp Bump specs
 * @param funnels flexing polycarbonate Hub funnel specs
 * @deprecated Use {@link ArenaFieldConfig}, which works for any season and has unit names written
 *     out. {@link #toFieldConfig} converts an existing specification.
 */
@Deprecated
public record ArenaFieldSpec(
    PerimeterSpec perimeter, List<BumpRamp> ramps, List<HubFunnel> funnels) {

  /** Defensively copies the ramp and funnel lists. */
  public ArenaFieldSpec {
    ramps = List.copyOf(Objects.requireNonNull(ramps, "ramps must not be null"));
    funnels = List.copyOf(Objects.requireNonNull(funnels, "funnels must not be null"));
  }

  /**
   * Compliant perimeter wall specification.
   *
   * @param allianceWallHeightM alliance glass height
   * @param sideWallHeightM side guardrail height
   * @param stiffnessNPerM spring stiffness
   * @param dampingNsPerM viscous damping
   * @param maxFlexM max elastic deflection
   * @param material material preset
   * @deprecated Use {@link ArenaFieldConfig.PerimeterConfig}.
   */
  @Deprecated
  public record PerimeterSpec(
      double allianceWallHeightM,
      double sideWallHeightM,
      double stiffnessNPerM,
      double dampingNsPerM,
      double maxFlexM,
      FieldMaterialPreset material) {}

  /**
   * Driveable 3D double-ramp Bump specification.
   *
   * @param name ramp name
   * @param xCenter center X
   * @param yCenter center Y
   * @param lengthX total X run
   * @param widthY total Y width
   * @param crestHeightM crest height
   * @param material material preset
   * @deprecated Use {@link ArenaFieldConfig.FieldRamp}.
   */
  @Deprecated
  public record BumpRamp(
      String name,
      double xCenter,
      double yCenter,
      double lengthX,
      double widthY,
      double crestHeightM,
      FieldMaterialPreset material) {}

  /**
   * Flexing hexagonal polycarbonate Hub funnel specification.
   *
   * @param name funnel name
   * @param alliance {@code "BLUE"} or {@code "RED"}, in upper case
   * @param xCenter center X
   * @param yCenter center Y
   * @param rimHeightM top rim Z
   * @param throatHeightM bottom throat Z
   * @param topRadiusM top opening apothem radius
   * @param throatRadiusM bottom throat apothem radius
   * @param stiffnessNmPerRad hinge stiffness
   * @param dampingNmsPerRad hinge damping
   * @param material material preset
   * @deprecated Use {@link ArenaFieldConfig.ScoringFunnel}, whose alliance is an {@link
   *     AllianceColor}.
   */
  @Deprecated
  public record HubFunnel(
      String name,
      String alliance,
      double xCenter,
      double yCenter,
      double rimHeightM,
      double throatHeightM,
      double topRadiusM,
      double throatRadiusM,
      double stiffnessNmPerRad,
      double dampingNmsPerRad,
      FieldMaterialPreset material) {}

  /** Widest carpet these specifications were made for. The side walls never stand farther apart. */
  private static final double MAX_FIELD_WIDTH_METERS = 8.07;

  // The block below each funnel and the net behind it, which this format cannot change.
  private static final double FUNNEL_BASE_WIDTH_METERS = 1.16;
  private static final double FUNNEL_BASE_HEIGHT_METERS = 1.08;
  private static final double FUNNEL_DECK_TILT_DEGREES = 12.0;
  private static final double NET_BEHIND_RIM_METERS = 0.06;
  private static final double NET_CENTER_ABOVE_RIM_METERS = 0.52;
  private static final double NET_WIDTH_METERS = 1.24;
  private static final double NET_HEIGHT_METERS = 1.04;
  private static final double NET_STIFFNESS_NM_PER_RAD = 12.0;
  private static final double NET_DAMPING_NMS_PER_RAD = 1.2;

  /**
   * Returns the official 2026 REBUILT compliant field spec (8.07 m carpet width).
   *
   * <p>A larger {@code fieldWidthMeters} is reduced to 8.07 m. The field pack of the world, such as
   * the 8.21 m wide {@code StandardArenaFieldProvider}, still sets the starting places and the
   * out-of-bounds limits. The center of the field is the middle between the bending walls.
   *
   * @param fieldLengthMeters field length in meters
   * @param fieldWidthMeters field width in meters
   * @return 2026 REBUILT spec
   * @deprecated Use {@code SimWorldConfig.withSeasonField("rebuilt")}, or {@code
   *     RebuiltField.createConfig()} in {@code yaps.fieldpack.rebuilt} for the field parts alone.
   */
  @Deprecated
  public static ArenaFieldSpec rebuilt2026Default(
      final double fieldLengthMeters, final double fieldWidthMeters) {
    double w = Math.min(fieldWidthMeters, MAX_FIELD_WIDTH_METERS);
    var perim =
        new PerimeterSpec(2.13, 0.51, 45000.0, 2400.0, 0.035, FieldMaterialPreset.POLYCARBONATE);
    var ramps =
        List.of(
            new BumpRamp(
                "blue_south_bump", 4.62, 2.38, 1.12, 1.85, 0.165, FieldMaterialPreset.HDPE),
            new BumpRamp(
                "blue_north_bump", 4.62, 5.69, 1.12, 1.85, 0.165, FieldMaterialPreset.HDPE),
            new BumpRamp(
                "red_south_bump",
                fieldLengthMeters - 4.62,
                2.38,
                1.12,
                1.85,
                0.165,
                FieldMaterialPreset.HDPE),
            new BumpRamp(
                "red_north_bump",
                fieldLengthMeters - 4.62,
                5.69,
                1.12,
                1.85,
                0.165,
                FieldMaterialPreset.HDPE));
    var funnels =
        List.of(
            new HubFunnel(
                "blue_hub_funnel",
                "BLUE",
                4.62,
                0.5 * w,
                1.83,
                1.25,
                0.54,
                0.28,
                35.0,
                1.8,
                FieldMaterialPreset.POLYCARBONATE),
            new HubFunnel(
                "red_hub_funnel",
                "RED",
                fieldLengthMeters - 4.62,
                0.5 * w,
                1.83,
                1.25,
                0.54,
                0.28,
                35.0,
                1.8,
                FieldMaterialPreset.POLYCARBONATE));
    return new ArenaFieldSpec(perim, ramps, funnels);
  }

  /**
   * Converts this specification to the format that replaces it. Both give the same simulation.
   *
   * <p>The result also contains the block below each funnel and the net behind it, which this
   * format adds to every funnel. A funnel whose alliance is not {@code "BLUE"} becomes red.
   *
   * @param fieldLengthMeters field length in meters
   * @param fieldWidthMeters field width in meters, reduced to 8.07 m if it is larger
   * @return the same field parts
   */
  public ArenaFieldConfig toFieldConfig(
      final double fieldLengthMeters, final double fieldWidthMeters) {
    return new ArenaFieldConfig(
        fieldLengthMeters,
        Math.min(fieldWidthMeters, MAX_FIELD_WIDTH_METERS),
        perimeter == null
            ? null
            : new ArenaFieldConfig.PerimeterConfig(
                perimeter.allianceWallHeightM(),
                perimeter.sideWallHeightM(),
                perimeter.stiffnessNPerM(),
                perimeter.dampingNsPerM(),
                perimeter.maxFlexM(),
                perimeter.material()),
        ramps.stream().map(ArenaFieldSpec::toFieldRamp).toList(),
        funnels.stream().map(ArenaFieldSpec::toScoringFunnel).toList(),
        funnels.stream().map(ArenaFieldSpec::toBackstopNet).toList());
  }

  private static ArenaFieldConfig.FieldRamp toFieldRamp(final BumpRamp ramp) {
    return new ArenaFieldConfig.FieldRamp(
        ramp.name(),
        ramp.xCenter(),
        ramp.yCenter(),
        ramp.lengthX(),
        ramp.widthY(),
        ramp.crestHeightM(),
        ramp.material());
  }

  private static boolean isBlue(final HubFunnel funnel) {
    return funnel.alliance().equalsIgnoreCase("BLUE");
  }

  private static ArenaFieldConfig.ScoringFunnel toScoringFunnel(final HubFunnel funnel) {
    return new ArenaFieldConfig.ScoringFunnel(
        funnel.name(),
        isBlue(funnel) ? AllianceColor.BLUE : AllianceColor.RED,
        funnel.xCenter(),
        funnel.yCenter(),
        funnel.rimHeightM(),
        funnel.throatHeightM(),
        funnel.topRadiusM(),
        funnel.throatRadiusM(),
        funnel.stiffnessNmPerRad(),
        funnel.dampingNmsPerRad(),
        funnel.material(),
        new ArenaFieldConfig.FunnelBase(
            FUNNEL_BASE_WIDTH_METERS,
            FUNNEL_BASE_HEIGHT_METERS,
            isBlue(funnel) ? FUNNEL_DECK_TILT_DEGREES : -FUNNEL_DECK_TILT_DEGREES));
  }

  private static ArenaFieldConfig.BackstopNet toBackstopNet(final HubFunnel funnel) {
    return new ArenaFieldConfig.BackstopNet(
        funnel.name() + "_net",
        isBlue(funnel)
            ? funnel.xCenter() + funnel.topRadiusM() + NET_BEHIND_RIM_METERS
            : funnel.xCenter() - funnel.topRadiusM() - NET_BEHIND_RIM_METERS,
        funnel.yCenter(),
        funnel.rimHeightM() + NET_CENTER_ABOVE_RIM_METERS,
        NET_WIDTH_METERS,
        NET_HEIGHT_METERS,
        NET_STIFFNESS_NM_PER_RAD,
        NET_DAMPING_NMS_PER_RAD,
        FieldMaterialPreset.NETTING);
  }

  /**
   * Appends compliant perimeter walls, 3D Bump ramps, and 6-panel hexagonal Hub funnels to MJCF.
   *
   * @param xml MJCF document to append to, after the robot and game-piece bodies
   * @param spec arena field specification
   * @param fieldLengthMeters field length in meters
   * @param fieldWidthMeters field width in meters
   * @deprecated Use {@link ArenaFieldConfig#toMjcf()}.
   */
  @Deprecated
  public static void appendMjcfElements(
      final StringBuilder xml,
      final ArenaFieldSpec spec,
      final double fieldLengthMeters,
      final double fieldWidthMeters) {
    if (spec != null) {
      xml.append(spec.toFieldConfig(fieldLengthMeters, fieldWidthMeters).toMjcf());
    }
  }
}
