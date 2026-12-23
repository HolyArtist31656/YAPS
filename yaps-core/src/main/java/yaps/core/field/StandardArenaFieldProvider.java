// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.List;
import java.util.Locale;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/**
 * Built-in {@link SeasonFieldProvider} for a generic 16.54 m by 8.21 m FRC competition arena.
 *
 * <p>This is the default field, and it is open carpet with four walls. As the only exception among
 * field packs, worlds do not load the two sample pillars in its manifest and its MJCF fragment, so
 * that existing simulations keep their results.
 *
 * <p>It is not the 2026 field, which is only 8.07 m wide. For that one, select {@code "rebuilt"}.
 */
public final class StandardArenaFieldProvider implements SeasonFieldProvider {

  /** Permanent identifier for the standard FRC competition arena field pack. */
  public static final String SEASON_ID = "standard-frc-arena";

  private static final double FIELD_LENGTH_METERS = 16.54;
  private static final double FIELD_WIDTH_METERS = 8.21;
  private static final double WALL_THICKNESS_METERS = 0.05;
  private static final double WALL_HEIGHT_METERS = 0.51;
  private static final String ASSET_DIGEST =
      "4f8a1d3c9b7e2056a4f1c8d9e3b2a7016c5d4e3f2a1b0c9d8e7f6a5b4c3d2e1f";

  private final SeasonFieldManifest manifest;

  /** Constructs the built-in standard arena field provider. */
  public StandardArenaFieldProvider() {
    List<SeasonFieldManifest.FieldObstacle> obstacles =
        List.of(
            new SeasonFieldManifest.FieldObstacle(
                "blue_midfield_pillar", 4.90, 4.105, 0.60, 0.25, 0.25, 0.60),
            new SeasonFieldManifest.FieldObstacle(
                "red_midfield_pillar", 11.64, 4.105, 0.60, 0.25, 0.25, 0.60));
    this.manifest =
        new SeasonFieldManifest(
            SEASON_ID,
            "Standard FRC Competition Arena",
            FIELD_LENGTH_METERS,
            FIELD_WIDTH_METERS,
            1.10,
            16,
            ASSET_DIGEST,
            obstacles);
  }

  @Override
  public String seasonIdentifier() {
    return SEASON_ID;
  }

  @Override
  public SeasonFieldManifest manifest() {
    return manifest;
  }

  @Override
  public String mjcfFieldFragment() {
    StringBuilder xml = new StringBuilder();
    xml.append("<field_geoms>\n");
    xml.append(
        String.format(
            Locale.ROOT,
            "  <geom name=\"south_wall\" type=\"box\" pos=\"%.3f %.3f %.3f\""
                + " size=\"%.3f %.3f %.3f\"/>\n",
            0.5 * FIELD_LENGTH_METERS,
            -0.5 * WALL_THICKNESS_METERS,
            0.5 * WALL_HEIGHT_METERS,
            0.5 * FIELD_LENGTH_METERS,
            0.5 * WALL_THICKNESS_METERS,
            0.5 * WALL_HEIGHT_METERS));
    xml.append(
        String.format(
            Locale.ROOT,
            "  <geom name=\"north_wall\" type=\"box\" pos=\"%.3f %.3f %.3f\""
                + " size=\"%.3f %.3f %.3f\"/>\n",
            0.5 * FIELD_LENGTH_METERS,
            FIELD_WIDTH_METERS + 0.5 * WALL_THICKNESS_METERS,
            0.5 * WALL_HEIGHT_METERS,
            0.5 * FIELD_LENGTH_METERS,
            0.5 * WALL_THICKNESS_METERS,
            0.5 * WALL_HEIGHT_METERS));
    for (SeasonFieldManifest.FieldObstacle obs : manifest.obstacles()) {
      xml.append(
          String.format(
              Locale.ROOT,
              "  <geom name=\"%s\" type=\"box\" pos=\"%.3f %.3f %.3f\""
                  + " size=\"%.3f %.3f %.3f\"/>\n",
              obs.name(),
              obs.centerXMeters(),
              obs.centerYMeters(),
              obs.centerZMeters(),
              obs.halfExtentXMeters(),
              obs.halfExtentYMeters(),
              obs.halfExtentZMeters()));
    }
    xml.append("</field_geoms>");
    return xml.toString();
  }
}
