// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.List;
import java.util.Objects;
import org.jspecify.annotations.Nullable;
import yaps.core.scene.FieldMaterialPreset;

/**
 * Field parts that bend, that robots drive over, or that game pieces are scored in.
 *
 * <p>It works for the game of any season. Pass it to {@code SimWorldConfig.withField(...)}, or
 * return it from an {@link ArenaFieldProvider}. All positions are in meters from the blue origin.
 *
 * @param fieldLengthMeters distance between the two alliance walls
 * @param fieldWidthMeters distance between the two side walls
 * @param perimeter walls that bend, or null for four rigid walls around the season field
 * @param ramps ramps that robots can drive over
 * @param funnels funnels that score game pieces
 * @param backstopNets nets that stop missed shots
 */
public record ArenaFieldConfig(
    double fieldLengthMeters,
    double fieldWidthMeters,
    @Nullable PerimeterConfig perimeter,
    List<FieldRamp> ramps,
    List<ScoringFunnel> funnels,
    List<BackstopNet> backstopNets) {

  /** Checks the field size and copies the lists. */
  public ArenaFieldConfig {
    requirePositive("fieldLengthMeters", fieldLengthMeters);
    requirePositive("fieldWidthMeters", fieldWidthMeters);
    ramps = List.copyOf(ramps);
    funnels = List.copyOf(funnels);
    backstopNets = List.copyOf(backstopNets);
  }

  /**
   * Four walls that robots can push outward a little.
   *
   * @param allianceWallHeightMeters height of the walls at the two ends of the field
   * @param sideWallHeightMeters height of the walls along the two sides
   * @param stiffnessNewtonsPerMeter force that pushes a wall out by one meter
   * @param dampingNewtonSecondsPerMeter force that resists a wall moving at one meter per second
   * @param maxDeflectionMeters farthest a wall may move outward. The simulated wall reaches its
   *     stop at 75 percent of this, and hard hits push it a little past the stop
   * @param material surface of the walls
   */
  public record PerimeterConfig(
      double allianceWallHeightMeters,
      double sideWallHeightMeters,
      double stiffnessNewtonsPerMeter,
      double dampingNewtonSecondsPerMeter,
      double maxDeflectionMeters,
      FieldMaterialPreset material) {

    /** Checks all values. */
    public PerimeterConfig {
      requirePositive("allianceWallHeightMeters", allianceWallHeightMeters);
      requirePositive("sideWallHeightMeters", sideWallHeightMeters);
      requireNonNegative("stiffnessNewtonsPerMeter", stiffnessNewtonsPerMeter);
      requireNonNegative("dampingNewtonSecondsPerMeter", dampingNewtonSecondsPerMeter);
      requireNonNegative("maxDeflectionMeters", maxDeflectionMeters);
      Objects.requireNonNull(material, "material");
    }
  }

  /**
   * A ramp that rises along X to a crest in its middle and falls again.
   *
   * @param name unique name
   * @param centerXMeters X of the crest
   * @param centerYMeters Y of the middle
   * @param lengthXMeters length along X, up and down together
   * @param widthYMeters width along Y
   * @param crestHeightMeters height of the crest above the carpet
   * @param material surface of the ramp
   */
  public record FieldRamp(
      String name,
      double centerXMeters,
      double centerYMeters,
      double lengthXMeters,
      double widthYMeters,
      double crestHeightMeters,
      FieldMaterialPreset material) {

    /** Checks all values. */
    public FieldRamp {
      requireName(name);
      requireFinite("centerXMeters", centerXMeters);
      requireFinite("centerYMeters", centerYMeters);
      requirePositive("lengthXMeters", lengthXMeters);
      requirePositive("widthYMeters", widthYMeters);
      requirePositive("crestHeightMeters", crestHeightMeters);
      Objects.requireNonNull(material, "material");
    }
  }

  /**
   * A funnel of six panels that bend. A game piece that reaches its throat counts as scored.
   *
   * @param name unique name
   * @param alliance alliance that scores in this funnel
   * @param centerXMeters X of the middle
   * @param centerYMeters Y of the middle
   * @param rimHeightMeters height of the upper edge
   * @param throatHeightMeters height of the lower edge
   * @param topRadiusMeters distance from the middle to a panel at the upper edge
   * @param throatRadiusMeters distance from the middle to a panel at the lower edge
   * @param stiffnessNewtonMetersPerRadian torque that bends a panel by one radian
   * @param dampingNewtonMeterSecondsPerRadian torque that resists a panel bending at one radian per
   *     second
   * @param material surface of the panels
   * @param base solid block below the funnel, or null for open space
   */
  public record ScoringFunnel(
      String name,
      AllianceColor alliance,
      double centerXMeters,
      double centerYMeters,
      double rimHeightMeters,
      double throatHeightMeters,
      double topRadiusMeters,
      double throatRadiusMeters,
      double stiffnessNewtonMetersPerRadian,
      double dampingNewtonMeterSecondsPerRadian,
      FieldMaterialPreset material,
      @Nullable FunnelBase base) {

    /** Checks all values. */
    public ScoringFunnel {
      requireName(name);
      Objects.requireNonNull(alliance, "alliance");
      requireFinite("centerXMeters", centerXMeters);
      requireFinite("centerYMeters", centerYMeters);
      requirePositive("throatHeightMeters", throatHeightMeters);
      if (!(rimHeightMeters > throatHeightMeters && Double.isFinite(rimHeightMeters))) {
        throw new IllegalArgumentException(
            "rimHeightMeters must be finite and above throatHeightMeters, but is "
                + rimHeightMeters);
      }
      requirePositive("topRadiusMeters", topRadiusMeters);
      requirePositive("throatRadiusMeters", throatRadiusMeters);
      requireNonNegative("stiffnessNewtonMetersPerRadian", stiffnessNewtonMetersPerRadian);
      requireNonNegative("dampingNewtonMeterSecondsPerRadian", dampingNewtonMeterSecondsPerRadian);
      Objects.requireNonNull(material, "material");
    }
  }

  /**
   * A square aluminum block with a tilted deck on top, centered below a funnel.
   *
   * @param widthMeters width along X and Y
   * @param heightMeters height of the block, without the deck
   * @param deckTiltDegrees tilt of the deck about the Y axis. A positive tilt lets game pieces roll
   *     toward +X
   */
  public record FunnelBase(double widthMeters, double heightMeters, double deckTiltDegrees) {

    /** Checks all values. */
    public FunnelBase {
      requirePositive("widthMeters", widthMeters);
      requirePositive("heightMeters", heightMeters);
      requireFinite("deckTiltDegrees", deckTiltDegrees);
    }
  }

  /**
   * An upright net across the X direction that swings when a game piece hits it.
   *
   * @param name unique name
   * @param centerXMeters X of the net
   * @param centerYMeters Y of the middle
   * @param centerZMeters height of the middle, which is also the axis the net swings about
   * @param widthYMeters width along Y
   * @param heightMeters distance from the lower to the upper edge
   * @param stiffnessNewtonMetersPerRadian torque that swings the net by one radian
   * @param dampingNewtonMeterSecondsPerRadian torque that resists swinging at one radian per second
   * @param material surface of the net
   */
  public record BackstopNet(
      String name,
      double centerXMeters,
      double centerYMeters,
      double centerZMeters,
      double widthYMeters,
      double heightMeters,
      double stiffnessNewtonMetersPerRadian,
      double dampingNewtonMeterSecondsPerRadian,
      FieldMaterialPreset material) {

    /** Checks all values. */
    public BackstopNet {
      requireName(name);
      requireFinite("centerXMeters", centerXMeters);
      requireFinite("centerYMeters", centerYMeters);
      requireFinite("centerZMeters", centerZMeters);
      requirePositive("widthYMeters", widthYMeters);
      requirePositive("heightMeters", heightMeters);
      requireNonNegative("stiffnessNewtonMetersPerRadian", stiffnessNewtonMetersPerRadian);
      requireNonNegative("dampingNewtonMeterSecondsPerRadian", dampingNewtonMeterSecondsPerRadian);
      Objects.requireNonNull(material, "material");
    }
  }

  /**
   * Returns these field parts as MJCF elements for a {@code <worldbody>}, with angles in degrees.
   *
   * <p>{@code SimWorld} calls this for you.
   *
   * @return MJCF elements without a wrapper around them
   */
  public String toMjcf() {
    return new ArenaFieldMjcfWriter(this).write();
  }

  private static void requireName(final String name) {
    if (Objects.requireNonNull(name, "name").isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
  }

  private static void requireFinite(final String field, final double value) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(field + " must be finite, but is " + value);
    }
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and above 0, but is " + value);
    }
  }

  private static void requireNonNegative(final String field, final double value) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(field + " must be finite and 0 or more, but is " + value);
    }
  }
}
